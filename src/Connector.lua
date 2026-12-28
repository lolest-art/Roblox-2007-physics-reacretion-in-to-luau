-- Connector.lua
-- Port of v8kernel/Connector.h + Connector.cpp
-- Implements: Connector (abstract), PointToPointBreakConnector,
-- NormalBreakConnector, RotateConnector, ContactConnector.

local Math        = require(script.Parent.Parent.util.Math)
local NormalId    = require(script.Parent.Parent.util.NormalId)
local KernelInput = require(script.Parent.KernelInput)
local Pair        = require(script.Parent.Pair)

local PairParams = Pair.PairParams

-- ═══════════════════════════════════════════════════════════════════════
-- Connector (abstract base)
-- ═══════════════════════════════════════════════════════════════════════
local Connector = {}
Connector.__index = Connector

function Connector.new()
	return setmetatable({ kernelIndex = -1 }, Connector)
end

function Connector:getKernelIndex(): number return self.kernelIndex end
function Connector:setKernelIndex(i: number) self.kernelIndex = i end

function Connector:computeForce(dt: number, throttling: boolean)
	error("Connector:computeForce is abstract")
end

function Connector:canThrottle(): boolean return false end
function Connector:getBroken(): boolean return false end
function Connector:potentialEnergy(): number return 0 end

-- ═══════════════════════════════════════════════════════════════════════
-- PointToPointBreakConnector
-- Spring between two points. Breaks when taxi-cab magnitude of force
-- exceeds breakForce.
-- ═══════════════════════════════════════════════════════════════════════
local PointToPointBreakConnector = setmetatable({}, { __index = Connector })
PointToPointBreakConnector.__index = PointToPointBreakConnector

function PointToPointBreakConnector.new(point0, point1, k: number, breakForce: number)
	local self = setmetatable(Connector.new(), PointToPointBreakConnector)
	self.point0 = point0
	self.point1 = point1
	self.k = k
	self.breakForce = breakForce
	self.broken = false
	return self
end

function PointToPointBreakConnector:forceToPoints(force: Vector3)
	self.point0:accumulateForce(-force)
	self.point1:accumulateForce(force)
end

function PointToPointBreakConnector:computeForce(dt: number, throttling: boolean)
	if self.broken then return end

	local delta = self.point1:getWorldPos() - self.point0:getWorldPos()
	local force = delta * -self.k

	local taxi = Math.taxiCabMagnitude(force)
	if taxi > self.breakForce then
		self.broken = true
	end

	self:forceToPoints(force)
end

function PointToPointBreakConnector:potentialEnergy(): number
	local delta = self.point1:getWorldPos() - self.point0:getWorldPos()
	local mag = delta.Magnitude
	return self.k * mag * mag * 0.5
end

function PointToPointBreakConnector:getBroken(): boolean
	return self.broken
end

-- ═══════════════════════════════════════════════════════════════════════
-- NormalBreakConnector
-- Like PointToPointBreakConnector, but breaks based on force projected
-- onto a normal axis (perpendicular to the glue face). Used by GlueJoint.
-- ═══════════════════════════════════════════════════════════════════════
local NormalBreakConnector = setmetatable({}, { __index = PointToPointBreakConnector })
NormalBreakConnector.__index = NormalBreakConnector

function NormalBreakConnector.new(point0, point1, k: number, breakForce: number, normalIdBody0: number)
	local self = setmetatable(PointToPointBreakConnector.new(point0, point1, k, breakForce), NormalBreakConnector)
	self.normalIdBody0 = normalIdBody0
	return self
end

function NormalBreakConnector:computeForce(dt: number, throttling: boolean)
	if self.broken then return end

	local body0 = self.point0:getBody()
	local cf = body0:getPV()
	local worldNormal = Math.getWorldNormal(self.normalIdBody0, cf)

	local delta = self.point1:getWorldPos() - self.point0:getWorldPos()
	local force = delta * -self.k

	local forceDot = force:Dot(worldNormal)
	if -forceDot > self.breakForce then
		self.broken = true
	end

	self:forceToPoints(force)
end

-- ═══════════════════════════════════════════════════════════════════════
-- RotateConnector
-- Hinge constraint. Uses 3 points on body0 (base, ray, ref0) and 1 point
-- on body1 (ref1) to measure the signed angle around the hinge axis, then
-- applies a restoring torque toward the goal.
-- ═══════════════════════════════════════════════════════════════════════
local RotateConnector = setmetatable({}, { __index = Connector })
RotateConnector.__index = RotateConnector

function RotateConnector.new(base0, ray0, ref0, ref1, kValue: number, armLength: number)
	local self = setmetatable(Connector.new(), RotateConnector)
	self.base0 = base0
	self.ray0 = ray0
	self.ref0 = ref0
	self.ref1 = ref1
	-- C++: k = kValue * armLength * armLength
	self.k = kValue * armLength * armLength
	self.lastRotation = 0
	self.windings = 0
	self.kernelInput = KernelInput.new()
	return self
end

function RotateConnector:getKernelInput()
	return self.kernelInput
end

function RotateConnector:computeForce(dt: number, throttling: boolean)
	local normal, rotation, _ = self:computeParams()

	-- Tell the input where we currently are; it will smooth toward the goal.
	self.kernelInput:setGoal(rotation)

	local _, currentGoal, _ = self.kernelInput:get()

	-- torque = normal * ((goal - rotation) * k)
	local torque = normal * ((currentGoal - rotation) * self.k)
	self.ref0:getBody():accumulateTorque(-torque)
	self.ref1:getBody():accumulateTorque(torque)
end

function RotateConnector:computeParams()
	local ray0base0_delta = self.ray0:getWorldPos() - self.base0:getWorldPos()
	local normal = ray0base0_delta.Unit

	local ref0base0_delta = self.ref0:getWorldPos() - self.base0:getWorldPos()
	local ref1base0_delta = self.ref1:getWorldPos() - self.base0:getWorldPos()

	local dot0 = normal:Dot(ref0base0_delta)
	local dot1 = normal:Dot(ref1base0_delta)

	local ref0perp = ref0base0_delta - normal * dot0
	local ref1perp = ref1base0_delta - normal * dot1

	local oldWindings = self.windings

	local tripleProd = ref0perp:Cross(ref1perp):Dot(normal)
	local dotProd = ref1perp:Dot(ref0perp)
	local result = math.atan2(tripleProd, dotProd)

	-- Winding detection: handle atan2 discontinuity when angle crosses ±π
	if self.lastRotation > math.pi / 2 then
		if result < -math.pi / 2 then
			self.windings = oldWindings + 1
		end
	elseif self.lastRotation < -math.pi / 2 then
		if result > math.pi / 2 then
			self.windings = oldWindings - 1
		end
	end

	local rotation = self.windings * 2 * math.pi + result
	local rotVel = rotation - (2 * math.pi * oldWindings + self.lastRotation)
	self.lastRotation = result

	return normal, rotation, rotVel
end

-- ═══════════════════════════════════════════════════════════════════════
-- ContactConnector
-- Simulates collision/contact between two bodies. Uses a GeoPair to
-- compute current contact geometry, then applies a normal spring force
-- plus friction based on tangential velocity.
-- ═══════════════════════════════════════════════════════════════════════
local ContactConnector = setmetatable({}, { __index = Connector })
ContactConnector.__index = ContactConnector

function ContactConnector.new(k: number, kNeg: number, kFriction: number)
	local self = setmetatable(Connector.new(), ContactConnector)
	self.geoPair = Pair.GeoPair.new()
	self.k = k
	self.kNeg = kNeg
	self.kFriction = kFriction
	self.firstApproach = 0
	self.threshold = 0
	self.forceMagLast = 0
	self.frictionOffset = Vector3.zero
	return self
end

function ContactConnector:setBallBall(b0, b1, radius0: number, radius1: number)
	self.geoPair:setBallBall(b0, b1, radius0, radius1)
end

function ContactConnector:setBallBlock(b0, b1, radius0: number, offset1, normId: number, pairType: number)
	self.geoPair:setBallBlock(b0, b1, radius0, offset1, normId, pairType)
end

function ContactConnector:setPointPlane(b0, b1, offset0, offset1, point0ID: number, norm1: number)
	self.geoPair:setPointPlane(b0, b1, offset0, offset1, point0ID, norm1)
end

function ContactConnector:setEdgeEdgePlane(b0, b1, offset0, offset1, norm0: number, norm1: number, planeID: number, edgeLength: number)
	self.geoPair:setEdgeEdgePlane(b0, b1, offset0, offset1, norm0, norm1, planeID, edgeLength)
end

function ContactConnector:setEdgeEdge(b0, b1, offset0, offset1, norm0: number, norm1: number)
	self.geoPair:setEdgeEdge(b0, b1, offset0, offset1, norm0, norm1)
end

function ContactConnector:match(b0, b1, pairType: number, param0: number, param1: number): boolean
	return self.geoPair:match(b0, b1, pairType, param0, param1)
end


function ContactConnector:computeForce(dt: number, throttling: boolean)
	local params = PairParams.new()
	self.geoPair:computeLengthNormalPosition(params)
	if params.length < 0 then
		-- Perpendicular and normal velocity at the contact point
		local normalVel, perpVel = self.geoPair:computeNormalPerpVel(params)

		-- Friction: track tangential motion, clamp against max friction
		self.frictionOffset = self.frictionOffset + perpVel * dt

		local k20 = self.k * 0.2
		local mag = self.frictionOffset.Magnitude * k20
		local maxFriction = self.kFriction * self.forceMagLast

		if maxFriction < mag and mag > 0.00000001 then
			self.frictionOffset = self.frictionOffset * (maxFriction / mag)
		end

		-- Remove normal component from friction offset
		self.frictionOffset = self.frictionOffset
		- params.normal * self.frictionOffset:Dot(params.normal)

		-- Threshold: exponential decay toward 0
		if self.threshold ~= 0 then
			self.threshold = (self.threshold + 0.01) * 0.999 - 0.01
		else
			self.threshold = (self.firstApproach == 0) and 0 or params.length
		end

		-- firstApproach: exponential decay toward 0
		if self.firstApproach ~= 0 then
			self.firstApproach = (self.firstApproach + 0.01) * 0.999 - 0.01
		else
			self.firstApproach = params.length
		end

		-- Force magnitude
		local kApplied = (normalVel < 0) and self.k or self.kNeg
		local v27 = (self.firstApproach - params.length) * kApplied
		self.forceMagLast = v27
		if params.length > self.threshold then
			self.forceMagLast = 0
		end

		-- Total force = normal * forceMagLast - friction
		local frictionForce = self.frictionOffset * k20
		local force = params.normal * self.forceMagLast - frictionForce
		self.geoPair:forceToBodies(force, params.position)
	else
		self.firstApproach = 0
		self.threshold = 0
		self.forceMagLast = 0
	end
end


function ContactConnector:canThrottle(): boolean
	return self.geoPair.body0.canThrottle and self.geoPair.body1.canThrottle
end

-- ── Exports ────────────────────────────────────────────────────────────
Connector.PointToPointBreakConnector = PointToPointBreakConnector
Connector.NormalBreakConnector      = NormalBreakConnector
Connector.RotateConnector           = RotateConnector
Connector.ContactConnector          = ContactConnector

return Connector