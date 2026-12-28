
-- WeldJoint.lua
-- Port of v8world/WeldJoint.h + v8world/WeldJoint.cpp

local RigidJoint = require(script.Parent.RigidJoint)
local Joint      = require(script.Parent.Joint)
local Primitive  = require(script.Parent.Primitive)

local WeldJoint = setmetatable({}, { __index = RigidJoint })
WeldJoint.__index = WeldJoint

function WeldJoint.new(prim0, prim1, jointCoord0, jointCoord1)
	return setmetatable(RigidJoint.new(prim0, prim1, jointCoord0, jointCoord1), WeldJoint)
end

function WeldJoint.newEmpty()
	return setmetatable(RigidJoint.newEmpty(), WeldJoint)
end

function WeldJoint:getJointType(): number
	return Joint.JointType.WELD_JOINT
end

local function compatibleSurfaces(p0, p1, nId0, nId1): boolean
	local s0 = p0:getSurfaceType(nId0)
	local s1 = p1:getSurfaceType(nId1)
	local WELD = Primitive.SurfaceType.WELD
	return s0 == WELD or s1 == WELD
end

function WeldJoint.canBuildJoint(p0, p1, nId0, nId1)
	if not compatibleSurfaces(p0, p1, nId0, nId1) then return nil end
	if not Joint.canBuildJointTight(p0, p1, nId0, nId1) then return nil end

	local c0, c1 = RigidJoint.faceIdToCoords(p0, p1, nId0, nId1)
	return WeldJoint.new(p0, p1, c0, c1)
end

return WeldJoint