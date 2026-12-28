-- Pair.lua
-- Port of v8kernel/Pair.h + v8kernel/Pair.cpp
-- Geometric contact pair: given two bodies and a "pair type" (ball-ball,
-- point-plane, etc.), computes length, normal, position, and normal/perp
-- velocities. Used by ContactConnector to generate collision forces.

local Math     = require(script.Parent.Parent.util.Math)
local NormalId = require(script.Parent.Parent.util.NormalId)

-- GeoPairType enum (matches Pair.h)
local GeoPairType = {
	BALL_BALL_PAIR         = 0,
	BALL_POINT_PAIR        = 1,
	BALL_EDGE_PAIR         = 2,
	BALL_PLANE_PAIR        = 3,
	POINT_PLANE_PAIR       = 4,
	EDGE_EDGE_PLANE_PAIR   = 5,
	EDGE_EDGE_PAIR         = 6,
}

-- ── PairParams ─────────────────────────────────────────────────────────
-- Result of computeLengthNormalPosition: describes the current contact
-- geometry between two bodies.
local PairParams = {}
PairParams.__index = PairParams

function PairParams.new()
	return setmetatable({
		normal = Vector3.zero,   -- unit normal from body0 toward body1
		length = 0,              -- signed distance (negative = penetrating)
		position = Vector3.zero, -- world position of the contact point
		rotVel = 0,              -- rotational velocity for RotateConnector (unused here)
	}, PairParams)
end

-- ── GeoPair ────────────────────────────────────────────────────────────
local GeoPair = {}
GeoPair.__index = GeoPair

function GeoPair.new()
	return setmetatable({
		geoPairType = -1,
		offset0 = nil,           -- Vector3, local offset on body0
		offset1 = nil,           -- Vector3, local offset on body1
		body0 = nil,
		body1 = nil,
		edgeLength0 = 0,
		-- PairData union (mirror all fields since Luau has no unions)
		normalID0 = 0,
		normalID1 = 0,
		radius0 = 0,
		radiusSum = 0,
		planeID = 0,
		point0ID = 0,
	}, GeoPair)
end

function GeoPair:getBody(i: number)
	return (i == 0) and self.body0 or self.body1
end

-- ── Setters (mirror Pair.h inline setters) ────────────────────────────
function GeoPair:setBallBall(b0, b1, radius0: number, radius1: number)
	self.body0 = b0
	self.body1 = b1
	self.radius0 = radius0
	self.radiusSum = radius0 + radius1
	self.geoPairType = GeoPairType.BALL_BALL_PAIR
end

function GeoPair:setBallBlock(b0, b1, radius0: number, offset1, normId: number, pairType: number)
	self.body0 = b0
	self.body1 = b1
	self.radius0 = radius0
	self.offset1 = offset1
	self.normalID1 = normId
	self.geoPairType = pairType
end

function GeoPair:setPointPlane(b0, b1, offset0, offset1, point0ID: number, norm1: number)
	self.body0 = b0
	self.body1 = b1
	self.offset0 = offset0
	self.offset1 = offset1
	self.point0ID = point0ID
	self.normalID1 = norm1
	self.geoPairType = GeoPairType.POINT_PLANE_PAIR
end

function GeoPair:setEdgeEdgePlane(b0, b1, offset0, offset1, norm0: number, norm1: number, planeID: number, edgeLength: number)
	self.body0 = b0
	self.body1 = b1
	self.offset0 = offset0
	self.offset1 = offset1
	self.planeID = planeID
	self.normalID0 = norm0
	self.normalID1 = norm1
	self.edgeLength0 = edgeLength
	self.geoPairType = GeoPairType.EDGE_EDGE_PLANE_PAIR
end

function GeoPair:setEdgeEdge(b0, b1, offset0, offset1, norm0: number, norm1: number)
	self.offset0 = offset0
	self.body0 = b0
	self.body1 = b1
	self.normalID0 = norm0
	self.normalID1 = norm1
	self.offset1 = offset1
	self.geoPairType = GeoPairType.EDGE_EDGE_PAIR
end

-- ── Match (used by BlockBlockContact to pair existing connectors) ─────
function GeoPair:match(b0, b1, pairType: number, param0: number, param1: number): boolean
	if pairType == GeoPairType.POINT_PLANE_PAIR then
		return b0 == self.body0 and b1 == self.body1
			and param0 == self.point0ID and param1 == self.normalID1
	elseif pairType == GeoPairType.EDGE_EDGE_PLANE_PAIR then
		return b0 == self.body0 and b1 == self.body1
			and param0 == self.normalID0 and param1 == self.normalID1
	else
		return (b0 == self.body0 and b1 == self.body1
			and param0 == self.normalID0 and param1 == self.normalID1)
			or (b0 == self.body1 and b1 == self.body0
				and param0 == self.normalID1 and param1 == self.normalID0)
	end
end

-- ── Dispatch ──────────────────────────────────────────────────────────
function GeoPair:computeLengthNormalPosition(params)
	local t = self.geoPairType
	if t == GeoPairType.POINT_PLANE_PAIR then
		self:computePointPlane(params)
	elseif t == GeoPairType.EDGE_EDGE_PLANE_PAIR then
		self:computeEdgeEdgePlane(params)
	elseif t == GeoPairType.BALL_BALL_PAIR then
		self:computeBallBall(params)
	elseif t == GeoPairType.BALL_PLANE_PAIR then
		self:computeBallPlane(params)
	elseif t == GeoPairType.BALL_POINT_PAIR then
		self:computeBallPoint(params)
	elseif t == GeoPairType.BALL_EDGE_PAIR then
		self:computeBallEdge(params)
	elseif t == GeoPairType.EDGE_EDGE_PAIR then
		self:computeEdgeEdge(params)
	end
end

-- ── BALL_BALL ─────────────────────────────────────────────────────────
function GeoPair:computeBallBall(params)
	local pv0 = self.body0:getPV()
	local pv1 = self.body1:getPV()

	local t0 = pv0.Position
	local t1 = pv1.Position

	params.normal = t1 - t0
	params.length = params.normal.Unit.Magnitude - self.radiusSum
	-- C++ does `.unitize()` which returns the pre-normalization length
	-- (magnitude). In Luau, Vector3.Unit has magnitude 1, but we need the
	-- pre-length. Recompute properly:
	local delta = t1 - t0
	local mag = delta.Magnitude
	if mag > 0 then
		params.normal = delta / mag
	else
		params.normal = Vector3.new(1, 0, 0)
	end
	params.length = mag - self.radiusSum
	params.position = params.normal * self.radius0 + t0
end

-- ── BALL_POINT ────────────────────────────────────────────────────────
function GeoPair:computeBallPoint(params)
	local body0PV = self.body0:getPV()
	local body0Trans = body0PV.Position
	local body1Pos = self.body1:getPV()

	local myoffset1 = self.offset1
	params.position = body1Pos:PointToWorldSpace(myoffset1)
	params.normal = params.position - body0Trans

	local mag = params.normal.Magnitude
	if mag > 0 then
		params.normal = params.normal / mag
	else
		params.normal = Vector3.new(1, 0, 0)
	end
	params.length = mag - self.radius0
end

-- ── BALL_EDGE ─────────────────────────────────────────────────────────
-- Helper: project `trans` onto the plane perpendicular to `normal`.
local function perpendicularComponent(normal: Vector3, trans: Vector3): Vector3
	return trans - normal * normal:Dot(trans)
end

function GeoPair:computeBallEdge(params)
	local body0PV = self.body0:getPV()
	local body0Trans = body0PV.Position
	local body1PV = self.body1:getPV()
	local worldPoint = body1PV:PointToWorldSpace(self.offset1)
	local normal = Math.getWorldNormal(self.normalID1, body1PV)

	local temp = worldPoint - body0Trans
	params.normal = perpendicularComponent(normal, temp)
	params.position = params.normal + body0Trans

	local mag = params.normal.Magnitude
	if mag > 0 then
		params.normal = params.normal / mag
	else
		params.normal = Vector3.new(1, 0, 0)
	end
	params.length = mag - self.radius0
end

-- ── BALL_PLANE ────────────────────────────────────────────────────────
function GeoPair:computeBallPlane(params)
	local body0PV = self.body0:getPV()
	local body0Trans = body0PV.Position
	local body1PV = self.body1:getPV()
	local worldPoint = body1PV:PointToWorldSpace(self.offset1)
	local normal = -Math.getWorldNormal(self.normalID1, body1PV)

	params.normal = normal

	local temp = worldPoint - body0Trans
	local proj = normal * normal:Dot(temp)
	params.position = body0Trans + proj
	params.length = proj.Magnitude - self.radius0
end

-- ── POINT_PLANE ───────────────────────────────────────────────────────
function GeoPair:computePointPlane(params)
	params.position = self.body0:getPV():PointToWorldSpace(self.offset0)
	local body1PV = self.body1:getPV()
	local body1World = body1PV:PointToWorldSpace(self.offset1)
	params.normal = -Math.getWorldNormal(self.normalID1, body1PV)
	params.length = params.normal:Dot(body1World - params.position)
end

-- ── EDGE_EDGE_PLANE ───────────────────────────────────────────────────
-- Clamp helper matching C++ `unkClampInline`:
local function clampSignedAbs(d: number, max: number): number
	if math.abs(d) > max then
		return max * Math.sign(d)
	end
	return d
end

function GeoPair:computeEdgeEdgePlane(params)
	local body0PV = self.body0:getPV()
	local body1PV = self.body1:getPV()

	local body0World = body0PV:PointToWorldSpace(self.offset0)
	local body1World = body1PV:PointToWorldSpace(self.offset1)

	local body0Normal = Math.getWorldNormal(self.normalID0, body0PV)
	local body1Normal = Math.getWorldNormal(self.normalID1, body1PV)

	local bodyDelta = body1World - body0World
	local normalDot = body0Normal:Dot(body1Normal)
	local compare = 1.0 - normalDot * normalDot

	params.normal = -Math.getWorldNormal(self.planeID, body1PV)

	if compare > 0.00001 then
		local body1Dot = -bodyDelta:Dot(body1Normal)
		local body0Dot = bodyDelta:Dot(body0Normal)
		local clamped = (body0Dot + normalDot * body1Dot) / compare
		clamped = clampSignedAbs(clamped, 6.0)
		params.position = body0Normal * clamped + body0World
		params.length = params.normal:Dot(body1World - params.position)
	else
		params.position = body0World
		params.length = 0
	end
end

-- ── EDGE_EDGE ─────────────────────────────────────────────────────────
function GeoPair:computeEdgeEdge(params)
	local body0CF = self.body0:getPV()
	local body1CF = self.body1:getPV()

	local body0World = body0CF:PointToWorldSpace(self.offset0)
	local body1World = body1CF:PointToWorldSpace(self.offset1)

	local body0Normal = Math.getWorldNormal(self.normalID0, body0CF)
	local body1Normal = Math.getWorldNormal(self.normalID1, body1CF)

	local delta = body1World - body0World
	local normalDot = body0Normal:Dot(body1Normal)
	local body0Dot = delta:Dot(body0Normal)
	local body1Dot = -delta:Dot(body1Normal)
	local compare = 1.0 - normalDot * normalDot

	if compare > 0.000001 then
		local calc1 = (body0Dot + body1Dot * normalDot) / compare
		local calc2 = (body1Dot + body0Dot * normalDot) / compare
		local p0 = body0World + body0Normal * calc1
		local p1 = body1World + body1Normal * calc2
		params.position = (p1 + p0) * 0.5
		params.normal = p0 - p1
		local mag = params.normal.Magnitude
		if mag > 0 then
			params.normal = params.normal / mag
		else
			params.normal = Vector3.new(1, 0, 0)
		end
		params.length = -mag
	else
		params.position = body0World
		params.normal = body0Normal
		params.length = 0
	end
end

-- ── Velocity computation ──────────────────────────────────────────────
function GeoPair:computeNormalPerpVel(params): (number, Vector3)
	local body0CF, v0lin, v0ang = self.body0:getPV()
	local body1CF, v1lin, v1ang = self.body1:getPV()

	-- linearVelocityAtPoint(p) = v + ω × (p - pos)
	local vel0 = v0lin + v0ang:Cross(params.position - body0CF.Position)
	local vel1 = v1lin + v1ang:Cross(params.position - body1CF.Position)

	local relVel = vel1 - vel0
	local velDot = params.normal:Dot(relVel)

	return velDot, relVel - params.normal * velDot
end

-- ── Force application ─────────────────────────────────────────────────
function GeoPair:forceToBodies(force: Vector3, position: Vector3)
	self.body0:accumulateForce(-force, position)
	self.body1:accumulateForce(force, position)
end

--function GeoPair:GetBody0()
--	return self.body0
--end

--function GeoPair:GetBody1()
--	return self.body1
--end
-- ── Exports ────────────────────────────────────────────────────────────
GeoPair.GeoPairType = GeoPairType
GeoPair.PairParams = PairParams

return {
	GeoPair     = GeoPair,
	PairParams  = PairParams,
	GeoPairType = GeoPairType,
}