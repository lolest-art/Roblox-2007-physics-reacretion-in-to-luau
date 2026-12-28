-- RotateJoint.lua
-- Port of v8world/RotateJoint.h + v8world/RotateJoint.cpp
-- Includes RotateJoint, RotateVJoint, RotatePJoint.
-- Now with real kernel wiring: 4 point-pair connectors for the axle,
-- plus a RotateConnector for motor/stepper driving.

local MultiJoint  = require(script.Parent.MultiJoint)
local Joint       = require(script.Parent.Joint)
local Primitive   = require(script.Parent.Primitive)
local NormalId    = require(script.Parent.Parent.util.NormalId)
local Math        = require(script.Parent.Parent.util.Math)
local Tolerance   = require(script.Parent.Parent.util.Tolerance)
local Face        = require(script.Parent.Parent.util.Face)
local SurfaceData = require(script.Parent.SurfaceData)
local Controller  = require(script.Parent.Controller)
local Connector   = require(script.Parent.Parent.v8kernel.Connector)
local Constants   = require(script.Parent.Parent.v8kernel.Constants)

local SurfaceType = Primitive.SurfaceType

-- Forward declarations
local RotateJoint
local RotateVJoint
local RotatePJoint

-- ═══════════════════════════════════════════════════════════════════════
-- RotateJoint (base)
-- ═══════════════════════════════════════════════════════════════════════
RotateJoint = setmetatable({}, { __index = MultiJoint })
RotateJoint.__index = RotateJoint

function RotateJoint.newEmpty()
	local self = setmetatable(MultiJoint.newEmpty(2), RotateJoint)
	self.rotateConnector = nil
	return self
end

function RotateJoint.new(axlePrim, holePrim, c0, c1)
	local self = setmetatable(MultiJoint.new(axlePrim, holePrim, c0, c1, 2), RotateJoint)
	self.rotateConnector = nil
	return self
end

function RotateJoint:getJointType(): number
	return Joint.JointType.ROTATE_JOINT
end

function RotateJoint:getAxlePrim() return self:getPrimitive(0) end
function RotateJoint:getHolePrim() return self:getPrimitive(1) end

function RotateJoint:getAxleId(): number
	return NormalId.Matrix3ToNormalId(self:getJointCoord(0))
end

function RotateJoint:getHoleId(): number
	return NormalId.Matrix3ToNormalId(self:getJointCoord(1))
end

-- ── putInKernel ───────────────────────────────────────────────────────
function RotateJoint:putInKernel(kernel)
	MultiJoint.putInKernel(self, kernel)

	local b0 = self:getAxlePrim():getBody()
	local b1 = self:getHolePrim():getBody()

	local cAxleWorld = b0:getPV() * self.jointCoord0
	local cHoleWorld = b1:getPV() * self.jointCoord1

	-- Hinge axis is column 2 (positive Z) of each world coord
	local vAxleWorld = cAxleWorld:VectorToWorldSpace(Vector3.new(0, 0, 1))
	local vHoleWorld = cHoleWorld:VectorToWorldSpace(Vector3.new(0, 0, 1))

	local jk = self:getJointK()

	-- Two point-pair connectors along the hinge axis (prevents drift)
	for i = 0, 1 do
		local multiplier = (i == 0) and -1.0 or 1.0

		local pAxleWorldPos = vAxleWorld * multiplier + cAxleWorld.Position
		local pHoleWorldPos = vHoleWorld * multiplier + cHoleWorld.Position

		local pAxleWorld = kernel:newPoint(b0, pAxleWorldPos)
		local pHoleWorld = kernel:newPoint(b1, pHoleWorldPos)

		local connector = Connector.PointToPointBreakConnector.new(
			pAxleWorld, pHoleWorld, jk, math.huge)
		self:addToMultiJoint(pAxleWorld, pHoleWorld, connector, kernel)
	end

	-- If stepper or motor, create the RotateConnector
	if self:getJointType() == Joint.JointType.ROTATE_P_JOINT
		or self:getJointType() == Joint.JointType.ROTATE_V_JOINT then

		local center0 = cAxleWorld.Position
		local perp = cAxleWorld:VectorToWorldSpace(Vector3.new(1, 0, 0))
		local marker0 = perp * 10.0 + center0

		local pMarker0 = kernel:newPoint(b0, marker0)
		local pMarker1 = kernel:newPoint(b1, marker0)

		local armLength = self:getTorqueArmLength()
		local connector = Connector.RotateConnector.new(
			self:getPoint(0), self:getPoint(2), pMarker0, pMarker1,
			jk, armLength)

		self.rotateConnector = connector
		self:addToMultiJoint(pMarker0, pMarker1, connector, kernel)
	end
end

function RotateJoint:removeFromKernel()
	self.rotateConnector = nil
	MultiJoint.removeFromKernel(self)
end

-- ── getTorqueArmLength ────────────────────────────────────────────────
function RotateJoint:getTorqueArmLength(): number
	local axlePrim = self:getAxlePrim()
	local holePrim = self:getHolePrim()

	local ownerSize = axlePrim:getGridSize()
	local otherSize = holePrim:getGridSize()

	local ownerId = self:getAxleId()
	local otherId = NormalId.normalIdOpposite(self:getHoleId())

	local function gridIndex(size, i)
		if i == 0 then return size.X elseif i == 1 then return size.Y else return size.Z end
	end

	local ownerMax = math.max(
		gridIndex(ownerSize, (2 + ownerId) % 3),
		gridIndex(ownerSize, (1 + ownerId) % 3))
	local otherMax = math.max(
		gridIndex(otherSize, (2 + otherId) % 3),
		gridIndex(otherSize, (1 + otherId) % 3))
	return math.min(ownerMax, otherMax) * 0.1
end

-- ── getChannelValue ───────────────────────────────────────────────────
function RotateJoint:getChannelValue(uiStepId: number): number
	local axlePrim = self:getAxlePrim()
	local axleSurface = axlePrim:getSurfaceData(self:getAxleId())

	local controller = axlePrim:getController()
	local value = 0
	if controller then
		value = controller:getValue(axleSurface.inputType)
	end

	local paramA = axleSurface.paramA
	local paramB = axleSurface.paramB
	local dt = Constants.uiDt() * uiStepId

	local IT = Controller.InputType
	if axleSurface.inputType == IT.NO_INPUT then
		return 0.0
	elseif axleSurface.inputType == IT.CONSTANT_INPUT then
		return paramB
	elseif axleSurface.inputType == IT.SIN_INPUT then
		return math.sin(dt * paramB) * paramA
	elseif axleSurface.inputType == IT.LEFT_TRACK_INPUT then
		if value < -0.1 then return value * math.abs(paramA)
		elseif value > 0.1 then return value * math.abs(paramB) end
		return 0.0
	elseif axleSurface.inputType == IT.RIGHT_TRACK_INPUT then
		if value < -0.1 then return -(value * math.abs(paramA))
		elseif value > 0.1 then return -(value * math.abs(paramB)) end
		return 0.0
	else
		if value < -0.1 then return -(value * paramA)
		elseif value > 0.1 then return value * paramB end
		return 0.0
	end
end

-- ── surfaceTypeToJoint factory ────────────────────────────────────────
function RotateJoint.surfaceTypeToJoint(surfaceType, axlePrim, holePrim, c0, c1)
	if surfaceType == SurfaceType.ROTATE then
		return RotateJoint.new(axlePrim, holePrim, c0, c1)
	elseif surfaceType == SurfaceType.ROTATE_P then
		return RotatePJoint.new(axlePrim, holePrim, c0, c1)
	elseif surfaceType == SurfaceType.ROTATE_V then
		return RotateVJoint.new(axlePrim, holePrim, c0, c1)
	end
	error("Unsupported surface type for RotateJoint")
end

-- ── canBuildJoint ─────────────────────────────────────────────────────
function RotateJoint.canBuildJoint(p0, p1, nId0, nId1)
	local s0 = p0:getSurfaceType(nId0)
	local s1 = p1:getSurfaceType(nId1)

	if not (s0 >= SurfaceType.ROTATE or s1 >= SurfaceType.ROTATE) then
		return nil
	end

	local c0 = p0:getCoordinateFrame()
	local c1 = p1:getCoordinateFrame()

	local n0 = Math.getWorldNormal(nId0, c0)
	local n1 = Math.getWorldNormal(nId1, c1)

	local holePtWorld = -n1
	if Math.angle(n0, holePtWorld) > 0.025 then
		return nil
	end

	local f0 = p0:getFaceInWorld(nId0)
	local f1 = p1:getFaceInWorld(nId1)

	if Face.hasOverlap(f0, f1, 0.35) and Face.overlapWithinPlanes(f0, f1, 0.05) then
		local center0 = f0:center()
		local center1 = f1:center()

		local inExtrusion0 = f0:fuzzyContainsInExtrusion(center0, 0.05)
		local inExtrusion1 = f1:fuzzyContainsInExtrusion(center1, 0.05)
		local cond0 = s0 >= SurfaceType.ROTATE and inExtrusion0
		local cond1 = s1 >= SurfaceType.ROTATE and inExtrusion1

		if not cond0 and not cond1 then return nil end

		local function sizeSum(v)
			return v.X + v.Y + v.Z
		end

		if (not cond0) or (cond1 and sizeSum(p0:getGridSize()) > sizeSum(p1:getGridSize())) then
			nId0, nId1 = nId1, nId0
			s0, s1 = s1, s0
			center0, center1 = center1, center0
			n0, n1 = n1, n0
			p0, p1 = p1, p0
		end

		local axleInP0 = p0:getFaceCoordInObject(nId0)
		local axlePtWorld = (p0:getCoordinateFrame() * axleInP0).Position
		local axlePtInP1 = p1:getCoordinateFrame():PointToObjectSpace(axlePtWorld)

		local oppNId1 = NormalId.normalIdOpposite(nId1)
		local byAtLeast = Math.toGridScalar(axlePtInP1, 0.1)

		local holeInP1 = CFrame.new(byAtLeast) * NormalId.normalIdToMatrix3(oppNId1)
		local holePtWorld = (p1:getCoordinateFrame() * holeInP1).Position

		if not Tolerance.pointsUnaligned(axlePtWorld, holePtWorld) then
			for i = 0, 1 do
				local multiplier = (i == 0) and 1.0 or -1.0
				local ref0 = axlePtWorld - n0 * multiplier
				local ref1 = holePtWorld + n1 * multiplier
				if Tolerance.pointsUnaligned(ref0, ref1) then
					return nil
				end
			end
			return RotateJoint.surfaceTypeToJoint(s0, p0, p1, axleInP0, holeInP1)
		end
	end

	return nil
end

-- ═══════════════════════════════════════════════════════════════════════
-- RotateVJoint (stepper)
-- ═══════════════════════════════════════════════════════════════════════
RotateVJoint = setmetatable({}, { __index = RotateJoint })
RotateVJoint.__index = RotateVJoint

function RotateVJoint.new(axlePrim, holePrim, c0, c1)
	return setmetatable(RotateJoint.new(axlePrim, holePrim, c0, c1), RotateVJoint)
end

function RotateVJoint.newEmpty()
	return setmetatable(RotateJoint.newEmpty(), RotateVJoint)
end

function RotateVJoint:getJointType(): number
	return Joint.JointType.ROTATE_V_JOINT
end

function RotateVJoint:canStepUi(): boolean return true end

function RotateVJoint:stepUi(uiStepId: number)
	local value = self:getChannelValue(uiStepId)
	local connector = self.rotateConnector
	if connector then
		local newValue = value / Constants.kernelStepsPerUiStep()
		connector:getKernelInput():setDelta(newValue)
	end

	if value ~= 0 then
		local world = self:getWorld()
		if world then
			world:ticklePrimitive(self:getAxlePrim())
			world:ticklePrimitive(self:getHolePrim())
		end
	end
end

-- ═══════════════════════════════════════════════════════════════════════
-- RotatePJoint (motor)
-- ═══════════════════════════════════════════════════════════════════════
RotatePJoint = setmetatable({}, { __index = RotateJoint })
RotatePJoint.__index = RotatePJoint

function RotatePJoint.new(axlePrim, holePrim, c0, c1)
	return setmetatable(RotateJoint.new(axlePrim, holePrim, c0, c1), RotatePJoint)
end

function RotatePJoint.newEmpty()
	return setmetatable(RotateJoint.newEmpty(), RotatePJoint)
end

function RotatePJoint:getJointType(): number
	return Joint.JointType.ROTATE_P_JOINT
end

function RotatePJoint:canStepUi(): boolean return true end

function RotatePJoint:stepUi(uiStepId: number)
	local value = self:getChannelValue(uiStepId)
	local connector = self.rotateConnector
	if connector then
		local function calcIncrement(v, currentGoal, steps)
			return (v - currentGoal) / steps
		end
		connector:getKernelInput():setGoalCalc(value, calcIncrement)
	end

	if value ~= 0 then
		local world = self:getWorld()
		if world then
			world:ticklePrimitive(self:getAxlePrim())
			world:ticklePrimitive(self:getHolePrim())
		end
	end
end

-- ═══════════════════════════════════════════════════════════════════════
-- Exports
-- ═══════════════════════════════════════════════════════════════════════
return {
	RotateJoint  = RotateJoint,
	RotateVJoint = RotateVJoint,
	RotatePJoint = RotatePJoint,
}