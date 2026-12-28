
-- SnapJoint.lua
-- Port of v8world/SnapJoint.h + v8world/SnapJoint.cpp
-- Stud + Inlet only.

local RigidJoint = require(script.Parent.RigidJoint)
local Joint      = require(script.Parent.Joint)
local Primitive  = require(script.Parent.Primitive)

local SnapJoint = setmetatable({}, { __index = RigidJoint })
SnapJoint.__index = SnapJoint

function SnapJoint.new(prim0, prim1, jointCoord0, jointCoord1)
	return setmetatable(RigidJoint.new(prim0, prim1, jointCoord0, jointCoord1), SnapJoint)
end

function SnapJoint.newEmpty()
	return setmetatable(RigidJoint.newEmpty(), SnapJoint)
end

function SnapJoint:getJointType(): number
	return Joint.JointType.SNAP_JOINT
end

local function compatibleSurfaces(p0, p1, nId0, nId1): boolean
	local s0 = p0:getSurfaceType(nId0)
	local s1 = p1:getSurfaceType(nId1)
	local STUDS = Primitive.SurfaceType.STUDS
	local INLET = Primitive.SurfaceType.INLET
	return (s0 == STUDS and s1 == INLET) or (s0 == INLET and s1 == STUDS)
end

function SnapJoint.canBuildJoint(p0, p1, nId0, nId1)
	if not compatibleSurfaces(p0, p1, nId0, nId1) then return nil end
	if not Joint.canBuildJointTight(p0, p1, nId0, nId1) then return nil end

	local c0, c1 = RigidJoint.faceIdToCoords(p0, p1, nId0, nId1)
	return SnapJoint.new(p0, p1, c0, c1)
end

return SnapJoint