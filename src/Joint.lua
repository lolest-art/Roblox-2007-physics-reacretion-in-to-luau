
-- Joint.lua
-- Port of v8world/Joint.h + v8world/Joint.cpp
-- Base class for all joints.

local Edge      = require(script.Parent.Edge)
local Math      = require(script.Parent.Parent.util.Math)
local NormalId  = require(script.Parent.Parent.util.NormalId)
local Face      = require(script.Parent.Parent.util.Face)

local Joint = setmetatable({}, { __index = Edge })
Joint.__index = Joint

-- JointType enum — MUST match Joint.h
Joint.JointType = {
	NO_JOINT       = 0,
	ROTATE_JOINT   = 1,
	ROTATE_P_JOINT = 2,
	ROTATE_V_JOINT = 3,
	GLUE_JOINT     = 4,
	ANCHOR_JOINT   = 5,
	WELD_JOINT     = 6,
	SNAP_JOINT     = 7,
	MOTOR_JOINT    = 8,
	FREE_JOINT     = 9,
}

function Joint.new(prim0, prim1, jointCoord0, jointCoord1)
	local self = setmetatable(Edge.new(prim0, prim1), Joint)
	self.jointOwner = nil
	self.active = false
	self._world = nil
	self.jointCoord0 = Math.snapToGridCFScalar(jointCoord0, 0.1)
	self.jointCoord1 = Math.snapToGridCFScalar(jointCoord1, 0.1)
	return self
end

function Joint.newEmpty()
	local self = setmetatable(Edge.new(nil, nil), Joint)
	self.jointOwner = nil
	self.active = false
	self._world = nil
	self.jointCoord0 = CFrame.new()
	self.jointCoord1 = CFrame.new()
	return self
end

function Joint:getEdgeType(): number
	return Edge.EdgeType.JOINT
end

function Joint:getJointType(): number
	return Joint.JointType.NO_JOINT
end

function Joint:isBreakable(): boolean return false end
function Joint:isBroken(): boolean return false end
function Joint:canStepUi(): boolean return false end
function Joint:stepUi(uiStepId: number) end

function Joint:joinsFace(p, face: number): boolean return false end
function Joint:isAligned(): boolean return true end
function Joint:align(pMove, pStay)
	error("Joint:align is abstract")
end

function Joint:setJointOwner(owner)
	self.jointOwner = owner
end
function Joint:getJointOwner() return self.jointOwner end

function Joint:getActive(): boolean return self.active end
function Joint:setActive(v: boolean) self.active = v end

function Joint:getJointCoord(i: number): CFrame
	return (i == 0) and self.jointCoord0 or self.jointCoord1
end

function Joint:setJointCoord(i: number, c: CFrame)
	local current = (i == 0) and self.jointCoord0 or self.jointCoord1
	if c ~= current then
		if i == 0 then self.jointCoord0 = c
		else self.jointCoord1 = c end

		local world = self:getWorld()
		if world then
			world:removeJoint(self)
			world:insertJoint(self)
		end
	end
end

function Joint:setPrimitive(i: number, p)
	local old = self:getPrimitive(i)
	if p ~= old then
		local world = self:getWorld()
		if world and old then
			world:onJointPrimitiveNulling(self, old)
		end
		Edge.setPrimitive(self, i, p)
		if world and p then
			world:onJointPrimitiveSet(self, p)
		end
	end
end

function Joint:getNormalId(i: number): number
	return NormalId.Matrix3ToNormalId(self:getJointCoord(i))
end

-- ── World back-reference ──────────────────────────────────────────────
function Joint:setWorld(w)
	self._world = w
end

function Joint:getWorld()
	return self._world
end

-- ── Kernel integration (overridden by subclasses) ─────────────────────
function Joint:putInKernel(kernel)
	-- Base no-op
end

function Joint:removeFromKernel()
	-- Base no-op
end

-- ── Static geometry checks ────────────────────────────────────────────
function Joint.canBuildJoint(p0, p1, nId0, nId1, angleMax, planarMax): boolean
	if not Math.fuzzyAxisAligned(p0:getCoordinateFrame(), p1:getCoordinateFrame(), angleMax) then
		return false
	end

	local f0 = p0:getFaceInWorld(nId0)
	local f1 = p1:getFaceInWorld(nId1)

	if not Face.hasOverlap(f0, f1, 0.35) then return false end
	if not Face.overlapWithinPlanes(f0, f1, planarMax) then return false end

	return true
end

function Joint.canBuildJointLoose(p0, p1, nId0, nId1): boolean
	return Joint.canBuildJoint(p0, p1, nId0, nId1, 0.05, 0.05)
end

function Joint.canBuildJointTight(p0, p1, nId0, nId1): boolean
	return Joint.canBuildJoint(p0, p1, nId0, nId1, 0.01, 0.01)
end

function Joint.isJoint(e): boolean
	return e:getEdgeType() == Edge.EdgeType.JOINT
end

function Joint.getJointTypeStatic(e): number
	if e:getEdgeType() == Edge.EdgeType.JOINT then
		return e:getJointType()
	end
	return Joint.JointType.NO_JOINT
end

function Joint.isAssemblyJoint(e): boolean
	return Joint.getJointTypeStatic(e) >= Joint.JointType.ANCHOR_JOINT
end

return Joint