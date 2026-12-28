
-- GlueJoint.lua
-- Port of v8world/GlueJoint.h + v8world/GlueJoint.cpp
-- A glue joint is a 4-point breakable joint simulated by
-- NormalBreakConnectors at the corners of the overlap face.

local MultiJoint = require(script.Parent.MultiJoint)
local Joint      = require(script.Parent.Joint)
local Primitive  = require(script.Parent.Primitive)
local Face       = require(script.Parent.Parent.util.Face)
local NormalId   = require(script.Parent.Parent.util.NormalId)
local Math       = require(script.Parent.Parent.util.Math)
local Connector  = require(script.Parent.Parent.v8kernel.Connector)

local GlueJoint = setmetatable({}, { __index = MultiJoint })
GlueJoint.__index = GlueJoint

function GlueJoint.newEmpty()
	local self = setmetatable(MultiJoint.newEmpty(4), GlueJoint)
	self.overlapInP0 = Face.new(Vector3.zero, Vector3.zero, Vector3.zero, Vector3.zero)
	self.overlapInP1 = Face.new(Vector3.zero, Vector3.zero, Vector3.zero, Vector3.zero)
	return self
end

function GlueJoint.new(p0, p1, jointCoord0, jointCoord1)
	local self = setmetatable(MultiJoint.new(p0, p1, jointCoord0, jointCoord1, 4), GlueJoint)

	local nId0 = NormalId.Matrix3ToNormalId(self.jointCoord0)
	local face0inP0 = p0:getFaceInObject(nId0)

	local nId1 = NormalId.normalIdOpposite(NormalId.Matrix3ToNormalId(self.jointCoord1))
	local face1inP1 = p1:getFaceInObject(nId1)

	local face0inJoint0 = face0inP0:toObjectSpace(self.jointCoord0)
	local face1inJoint1 = face1inP1:toObjectSpace(self.jointCoord1)

	local overlapInJoint0 = face0inJoint0:projectOverlapOnMe(face1inJoint1)
	overlapInJoint0:snapToGrid(0.1)

	self.overlapInP0 = overlapInJoint0:toWorldSpace(self.jointCoord0)
	self.overlapInP1 = overlapInJoint0:toWorldSpace(self.jointCoord1)
	return self
end

function GlueJoint:getJointType(): number
	return Joint.JointType.GLUE_JOINT
end

function GlueJoint:isBreakable(): boolean
	return true
end

function GlueJoint:getMaxForce(): number
	local size = self.overlapInP0:size()
	local Constants = require(script.Parent.Parent.v8kernel.Constants)
	-- Units::kmsForceToRbx(x) = x * 20
	return Constants.getKmsMaxJointForce(size.X, size.Y) * 20.0
end

-- ── Kernel integration ────────────────────────────────────────────────
function GlueJoint:putInKernel(kernel)
	MultiJoint.putInKernel(self, kernel)

	local b0 = self:getPrimitive(0):getBody()
	local b1 = self:getPrimitive(1):getBody()
	local jk = self:getJointK()
	local maxForce = self:getMaxForce()
	local nId0 = NormalId.Matrix3ToNormalId(self.jointCoord0)

	-- overlapInP0 is in p0's local space; overlapInP1 is in p1's.
	-- Convert each to world via the corresponding body's PV.
	local cf0 = b0:getPV()
	local cf1 = b1:getPV()

	for i = 0, 3 do
		local world0 = cf0:PointToWorldSpace(self.overlapInP0:get(i))
		local world1 = cf1:PointToWorldSpace(self.overlapInP1:get(i))

		local p0 = kernel:newPoint(b0, world0)
		local p1 = kernel:newPoint(b1, world1)

		local connector = Connector.NormalBreakConnector.new(p0, p1, jk, maxForce, nId0)
		self:addToMultiJoint(p0, p1, connector, kernel)
	end
end

local function compatibleSurfaces(p0, p1, nId0, nId1): boolean
	local s0 = p0:getSurfaceType(nId0)
	local s1 = p1:getSurfaceType(nId1)
	local GLUE = Primitive.SurfaceType.GLUE
	return s0 == GLUE or s1 == GLUE
end

function GlueJoint.canBuildJoint(p0, p1, nId0, nId1)
	if not compatibleSurfaces(p0, p1, nId0, nId1) then return nil end
	if not Joint.canBuildJointLoose(p0, p1, nId0, nId1) then return nil end

	local f0 = p0:getFaceInWorld(nId0)
	local f1 = p1:getFaceInWorld(nId1)

	local overlapOn0 = f0:projectOverlapOnMe(f1)
	local overlapOn1 = f1:projectOverlapOnMe(f0)

	local offsetInP0 = overlapOn0:toObjectSpace(p0:getCoordinateFrame())
	local offsetInP1 = overlapOn1:toObjectSpace(p1:getCoordinateFrame())

	offsetInP0:snapToGrid(0.1)
	offsetInP1:snapToGrid(0.1)

	local offset0World = offsetInP0:toWorldSpace(p0:getCoordinateFrame())
	local offset1World = offsetInP1:toWorldSpace(p1:getCoordinateFrame())

	if not Face.cornersAligned(offset0World, offset1World, 0.05) then
		return nil
	end

	local jointCoord0 = p0:getFaceCoordInObject(nId0)
	local jointCoord0InWorld = p0:getCoordinateFrame() * jointCoord0
	local jc0InP1 = p1:getCoordinateFrame():ToObjectSpace(jointCoord0InWorld)
	local jointCoord1 = Math.snapToGridCFScalar(jc0InP1, 0.1)

	return GlueJoint.new(p0, p1, jointCoord0, jointCoord1)
end

return GlueJoint