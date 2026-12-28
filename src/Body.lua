
-- Body.lua
-- Port of v8kernel/Body.h + Body.cpp
-- A Body stores position/rotation/velocity/mass/moment and participates
-- in a parent chain (for assemblies). One Body with no parent has a
-- SimBody integrator; child Bodies just track their relative transform.

local Math       = require(script.Parent.Parent.util.Math)
local Matrix3    = require(script.Parent.Parent.G3D.Matrix3)
local SimBody    = require(script.Parent.SimBody)
local Cofm       = require(script.Parent.Cofm)
local Link       = require(script.Parent.Link)

local Body = {}
Body.__index = Body

-- Global state index counter (matches Body::getNextStateIndex)
local _nextStateIndex = 0
function Body.getNextStateIndex(): number
	_nextStateIndex = _nextStateIndex + 1
	if _nextStateIndex >= 0x7FFFFFFF then _nextStateIndex = 1 end
	return _nextStateIndex
end

function Body.new()
	local self = setmetatable({
		index = -1,
		canThrottle = true,
		cofm = nil,
		root = nil,
		parent = nil,
		link = nil,
		simBody = nil,
		stateIndex = Body.getNextStateIndex(),
		moment = Matrix3.identity(),
		mass = 0,
		pv = CFrame.new(),
		_velocityLinear = Vector3.zero,
		_velocityAngular = Vector3.zero,
		meInParent = CFrame.new(),
		children = {},
	}, Body)
	self.root = self
	self.simBody = SimBody.new(self)
	return self
end

-- ── State index ────────────────────────────────────────────────────────
function Body:advanceStateIndex()
	self.stateIndex = Body.getNextStateIndex()
end

function Body:getStateIndex(): number
	self:updatePV()
	return self.stateIndex
end

function Body:getKernelIndex(): number return self.index end
function Body:setKernelIndex(i: number) self.index = i end

-- ── PV access (position + velocity) ───────────────────────────────────
function Body:getPV()
	self:updatePV()
	return self.pv, self._velocityLinear, self._velocityAngular
end

function Body:GetCFrame()
	self:updatePV()
	return self.pv
end

function Body:setPv(cf: CFrame, linVel: Vector3, angVel: Vector3)
	if self.parent then
		-- C++ asserts; we no-op
		return
	end
	self.pv = cf
	self._velocityLinear = linVel
	self._velocityAngular = angVel
	if self.simBody then
		self.simBody:makeDirty()
	end
	self:advanceStateIndex()
end

function Body:setCoordinateFrame(cf: CFrame)
	self:updatePV()
	self:setPv(cf, self._velocityLinear, self._velocityAngular)
end

function Body:setVelocity(linVel: Vector3, angVel: Vector3)
	if not self.parent then
		self._velocityLinear = linVel
		self._velocityAngular = angVel
		self:advanceStateIndex()
		if self.simBody then
			self.simBody:makeDirty()
		end
	end
end

function Body:getVelocity(): (Vector3, Vector3)
	self:updatePV()
	return self._velocityLinear, self._velocityAngular
end

-- ── Parent chain / PV update ──────────────────────────────────────────
function Body:updatePV()
	if not self.parent then return end
	if self.stateIndex == self.root:getStateIndex() then return end

	self.parent:updatePV()
	local parentPV = self.parent.pv
	local meInParent = self:getMeInParent()
	-- Compose: world = parentWorld * meInParent
	self.pv = parentPV * meInParent
	self._velocityLinear = parentPV:VectorToWorldSpace(Vector3.zero)  -- TODO: correct for rotation
	self.stateIndex = self.root:getStateIndex()
end

function Body:getMeInParent(): CFrame
	if self.link then
		return self.link:getChildInParent()
	end
	return self.meInParent
end

function Body:setMeInParent(cf: CFrame)
	if self.link then
		self.link:setBody(nil)
		self.link = nil
	end
	if self.parent then
		self.meInParent = cf
		self:makeCofmDirty()
		self.root:advanceStateIndex()
	end
end

function Body:setMeInParentLink(l)
	self.link = l
	if self.parent then
		self:makeCofmDirty()
		self.root:advanceStateIndex()
	end
end

function Body:setParent(newParent)
	if self.parent == newParent then return end

	if self.link then
		self.link:setBody(nil)
		self.link = nil
	end

	if self.parent then
		self.parent:onChildRemoved(self)
	else
		-- was a root; drop simBody
		if self.simBody then
			self.simBody = nil
		end
	end

	self.parent = newParent

	if newParent then
		newParent:onChildAdded(self)
	else
		self.simBody = SimBody.new(self)
	end

	local myRoot = self.parent and self.parent:calcRoot() or self
	myRoot:advanceStateIndex()
	self:resetRoot(myRoot)
end

function Body:calcRoot()
	return self.parent and self.parent:calcRoot() or self
end

function Body:resetRoot(newRoot)
	self.root = newRoot
	for _, c in ipairs(self.children) do
		c:resetRoot(newRoot)
	end
end

function Body:getRoot() return self.root end
function Body:getParent() return self.parent end
function Body:getLink() return self.link end

-- ── Children ───────────────────────────────────────────────────────────
function Body:numChildren(): number return #self.children end

function Body:getChild(i: number)
	return self.children[i + 1]  -- C++ is 0-indexed
end

function Body:onChildAdded(child)
	self:makeCofmDirty()
	table.insert(self.children, child)
	if not self.cofm then
		self.cofm = Cofm.new(self)
	end
end

function Body:onChildRemoved(child)
	for i, c in ipairs(self.children) do
		if c == child then
			table.remove(self.children, i)
			break
		end
	end
	if #self.children == 0 then
		self.cofm = nil
	end
	self:makeCofmDirty()
end

-- ── Mass / moment ─────────────────────────────────────────────────────
function Body:getMass(): number return self.mass end

function Body:setMass(m: number)
	if self.mass ~= m then
		self:makeCofmDirty()
		self.mass = m
	end
end

function Body:getIBody()
	self:updatePV()
	return self.moment
end

function Body:setMoment(m)
	self:makeCofmDirty()
	self.moment = m
end

function Body:getBranchMass(): number
	return self.cofm and self.cofm:getMass() or self.mass
end

function Body:getBranchIBody()
	return self.cofm and self.cofm:getMoment() or self.moment
end

function Body:getBranchIWorld()
	self:updatePV()
	local iBody = self:getBranchIBody()
	local rot = Matrix3.fromCFrame(self.pv.Rotation)
	return Matrix3.mul(Matrix3.mul(rot, iBody), Matrix3.transpose(rot))
end

function Body:getBranchCofmPos(): Vector3
	if self.cofm then
		return self.pv:PointToWorldSpace(self.cofm:getCofmInBody())
	end
	return self.pv.Position
end

function Body:getBranchCofmCoordinateFrame(): CFrame
	return CFrame.new(self:getBranchCofmPos()) * self.pv.Rotation
end

function Body:getIWorld()
	local iBody = self:getIBody()
	local rot = Matrix3.fromCFrame(self.pv.Rotation)
	return Matrix3.mul(Matrix3.mul(rot, iBody), Matrix3.transpose(rot))
end

function Body:getCofmOffset(): Vector3
	if self.cofm then return self.cofm:getCofmInBody() end
	return Vector3.zero
end

-- ── Cofm dirty propagation ────────────────────────────────────────────
function Body:makeCofmDirty()
	if self.cofm and self.cofm:getIsDirty() then
		return
	end
	if self.parent then
		self.parent:makeCofmDirty()
	else
		if self.simBody then self.simBody:makeDirty() end
		if self.cofm then self.cofm:makeDirty() end
	end
end

-- ── Accumulators (forwards to SimBody) ─────────────────────────────────
function Body:accumulateForce(force: Vector3, worldPos: Vector3)
	if self.root.simBody then
		self.root.simBody:accumulateForce(force, worldPos)
	end
end

function Body:accumulateTorque(torque: Vector3)
	if self.root.simBody then
		self.root.simBody:accumulateTorque(torque)
	end
end

function Body:resetAccumulators()
	if self.root.simBody then
		self.root.simBody:resetAccumulators()
	end
end

-- ── Step ───────────────────────────────────────────────────────────────
function Body:step(dt: number, throttling: boolean)
	if throttling and self.canThrottle then
		self.simBody:resetAccumulators()
	else
		self.simBody:step(dt)
		self.pv = self.simBody.pv
		self._velocityLinear = self.simBody._velocityLinear
		self._velocityAngular = self.simBody._velocityAngular
		self:advanceStateIndex()
	end
end

-- ── World body (static body at origin) ────────────────────────────────
local _worldBody = nil
function Body.getWorldBody()
	if not _worldBody then
		_worldBody = Body.new()
	end
	return _worldBody
end

-- ── Equality helper for internal use ───────────────────────────────────
function Body:equals(other): boolean
	return self == other
end

function Body:getIWorldAtPoint(point)
	self:updatePV()
	local iBody = self:getIBody()
	local rot = Matrix3.fromCFrame(self.pv.Rotation)
	local iWorldAtCofm = Matrix3.mul(Matrix3.mul(rot, iBody), Matrix3.transpose(rot))
	return Math.getIWorldAtPoint(self.pv.Position, point, iWorldAtCofm, self.mass)
end


function Body:getBranchIWorldAtPoint(point)
	self:updatePV()
	local iBody = self:getBranchIBody()
	local rot = Matrix3.fromCFrame(self.pv.Rotation)
	local iWorldAtCofm = Matrix3.mul(Matrix3.mul(rot, iBody), Matrix3.transpose(rot))
	return Math.getIWorldAtPoint(self:getBranchCofmPos(), point, iWorldAtCofm, self:getBranchMass())
end

return Body