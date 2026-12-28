-- Clump.lua
-- Port of v8world/Clump.h + Clump.cpp
-- A Clump is a group of primitives connected by RigidJoints.
-- One primitive is the root; others are descendants via spanning tree.

local Anchor = require(script.Parent.Anchor)

-- ── SpanLink ───────────────────────────────────────────────────────────
local SpanLink = {}
SpanLink.__index = SpanLink

function SpanLink.new(parent, joint)
	return setmetatable({ parent = parent, joint = joint }, SpanLink)
end

function SpanLink.isSpanningJoint(r)
	local prim0 = r:getPrimitive(0)
	local prim1 = r:getPrimitive(1)
	local body0 = prim0:getBody()
	local body1 = prim1:getBody()
	if body1:getParent() == body0 then
		return prim0
	elseif body0:getParent() == body1 then
		return prim1
	end
	return nil
end

function SpanLink.isDownstreamSpanningJoint(p, r)
	local prim = SpanLink.isSpanningJoint(r)
	return prim ~= nil and prim == p
end

function SpanLink.bestSpanLink(s0, s1)
	local p0 = s0.parent
	local p1 = s1.parent
	if p0 then
		if p1 then
			local p0cd = p0:getClumpDepth()
			local p1cd = p1:getClumpDepth()
			if p0cd ~= p1cd then
				return (p0cd > p1cd) and s0 or s1
			else
				local p0ps = p0:getPlanarSize()
				local p1ps = p1:getPlanarSize()
				return (p0ps > p1ps) and s0 or s1
			end
		else
			return s0
		end
	else
		return s1
	end
end

-- ── Clump ──────────────────────────────────────────────────────────────
local Clump = {}
Clump.__index = Clump

Clump.Sim = {
	AWAKE            = 3,
	SLEEPING_CHECKING = 4,
	SLEEPING_DEEPLY   = 5,
}

function Clump.new(root)
	local self = setmetatable({
		sleepStatus        = Clump.Sim.AWAKE,
		assembly           = nil,
		rootPrimitive      = root,
		anchor             = nil,
		canSleep           = true,
		primitives         = {},
		inconsistentJoints = {},
		_maxRadiusCache    = nil,
	}, Clump)
	self.primitives[root] = true
	root:setClump(self)
	root:setClumpDepth(0)
	return self
end

-- ── Accessors ──────────────────────────────────────────────────────────
function Clump:getRootPrimitive() return self.rootPrimitive end
function Clump:getAssembly() return self.assembly end
function Clump:setAssembly(a) self.assembly = a end
function Clump:getAnchored() return self.anchor ~= nil end
function Clump:getCanSleep() return self.canSleep end
function Clump:getSleepStatus() return self.sleepStatus end
function Clump:moving()
	return not self:getAnchored() and self.sleepStatus == Clump.Sim.AWAKE
end

function Clump:size()
	local n = 0
	for _ in pairs(self.primitives) do n = n + 1 end
	return n
end

function Clump:getRootBody() return self.rootPrimitive:getBody() end
function Clump:containsPrimitive(p) return self.primitives[p] == true end
function Clump:containsInconsistent(r) return self.inconsistentJoints[r] == true end
function Clump:getInconsistents() return self.inconsistentJoints end
function Clump:addInconsistent(r) self.inconsistentJoints[r] = true end
function Clump:removeInconsistent(r) self.inconsistentJoints[r] = nil end

function Clump:addAnchor(a)
	assert(not self.anchor, "addAnchor: already anchored")
	assert(a:getPrimitive() == self.rootPrimitive, "addAnchor: wrong primitive")
	self.anchor = a
end

function Clump:removeAnchor()
	assert(self.anchor, "removeAnchor: not anchored")
	local a = self.anchor
	self.anchor = nil
	return a
end

-- ── Primitive addition / removal ───────────────────────────────────────
-- `p` is the new primitive; `parent` is the existing clump member it
-- attaches to; `j` is the RigidJoint between them.
function Clump:addPrimitive(p, parent, j)
	self._maxRadiusCache = nil
	assert(not p:getAnchorObject(), "addPrimitive: anchored primitive")
	assert(not p:getClump(), "addPrimitive: primitive already clumped")
	assert(p:getClumpDepth() == -1, "addPrimitive: bad depth")

	p:setClump(self)
	self:_setParent(p, parent, j)
	self.primitives[p] = true
	if not p:getCanSleep() then self.canSleep = false end
end

function Clump:removePrimitive(p)
	if p == self.rootPrimitive then self.rootPrimitive = nil end
	self._maxRadiusCache = nil
	p:setClump(nil)
	p:setClumpDepth(-1)
	p:getBody():setParent(nil)
	self.primitives[p] = nil
	self.canSleep = self:_computeCanSleep()
end

function Clump:removeAllPrimitives()
	local list = {}
	for p in pairs(self.primitives) do table.insert(list, p) end
	for _, p in ipairs(list) do self:removePrimitive(p) end
end

function Clump:_computeCanSleep()
	for p in pairs(self.primitives) do
		if not p:getCanSleep() then return false end
	end
	return true
end

function Clump:onPrimitiveCanSleepChanged(p)
	assert(self:containsPrimitive(p))
	if p:getCanSleep() and not self.canSleep then
		self.canSleep = self:_computeCanSleep()
	elseif not p:getCanSleep() and self.canSleep then
		self.canSleep = false
	end
end

-- ── Parent chain / spanning tree ──────────────────────────────────────
function Clump:_setParent(p, newParent, joint)
	p:setClumpDepth(newParent:getClumpDepth() + 1)
	-- `joint` is passed in — C++ looks it up via Primitive::getJoint,
	-- but we accept it as a param to avoid a circular require on hot path.
	local j = joint or require(script.Parent.Primitive).getJoint(p, newParent)
	p:getBody():setParent(newParent:getBody())
	p:getBody():setMeInParent(j:getChildInParent(newParent, p))
end

function Clump:_inSpanTree(p, treeRoot)
	local treeBody = treeRoot:getBody()
	local body = p:getBody()
	while body do
		if body == treeBody then return true end
		body = body:getParent()
	end
	return false
end

function Clump:_findBestOutsideLink(treeRoot, current)
	local best = SpanLink.new(nil, nil)
	local r = current:getFirstRigid()
	while r do
		local other = r:otherPrimitive(current)
		local prim = SpanLink.isSpanningJoint(r)
		if prim then
			if prim == current then
				local outside = self:_findBestOutsideLink(treeRoot, other)
				best = SpanLink.bestSpanLink(best, outside)
			end
		else
			if other:getClump() == current:getClump() then
				if not self:_inSpanTree(other, treeRoot) then
					local outside = SpanLink.new(other, r)
					best = SpanLink.bestSpanLink(best, outside)
				end
			end
		end
		r = current:getNextRigid(r)
	end
	return best
end

function Clump:_setSpanParent(onTree, stop)
	local r = onTree:getFirstRigid()
	while r do
		if r ~= stop then
			local prim = SpanLink.isSpanningJoint(r)
			if prim and prim ~= onTree then
				self:_setSpanParent(prim, stop)
				onTree:getBody():setParent(nil)
				self:_setParent(prim, onTree, r)
			end
		end
		r = onTree:getNextRigid(r)
	end
end

function Clump:_renumberSpanTree(onTree)
	local r = onTree:getFirstRigid()
	while r do
		local p = SpanLink.isSpanningJoint(r)
		if p and p == onTree then
			local other = r:otherPrimitive(onTree)
			other:setClumpDepth(onTree:getClumpDepth() + 1)
			self:_renumberSpanTree(other)
		end
		r = onTree:getNextRigid(r)
	end
end

-- Called when a rigid joint is removed from the clump. Tries to
-- re-connect the tree if possible. Returns true if successful.
function Clump:spanningTreeAdjust(removing)
	local prim = SpanLink.isSpanningJoint(removing)
	if not prim then return false end

	local otherPrim = removing:otherPrimitive(prim)

	local best = self:_findBestOutsideLink(otherPrim, otherPrim)
	local joint = best.joint
	local parent = best.parent
	if parent then
		local otherPrimLink = joint:otherPrimitive(parent)
		self:_setSpanParent(otherPrimLink, removing)
		self:_setParent(otherPrimLink, parent, joint)
		self:_renumberSpanTree(otherPrimLink)
		return true
	end
	return false
end

-- ── Rigid joint collection (BFS) ──────────────────────────────────────
function Clump:getRigidJoints(internalRigids, externalRigids)
	local queue = { self.rootPrimitive }
	local idx = 1
	local visited = { [self.rootPrimitive] = true }

	while idx <= #queue do
		local p = queue[idx]; idx = idx + 1

		local r = p:getFirstRigid()
		while r do
			local p0 = r:getPrimitive(0)
			local p1 = r:getPrimitive(1)
			if p0:getClump() == self and p1:getClump() == self then
				if not internalRigids[r] then
					internalRigids[r] = true
					local other = r:otherPrimitive(p)
					if not visited[other] then
						visited[other] = true
						table.insert(queue, other)
					end
				end
			else
				externalRigids[r] = true
			end
			r = p:getNextRigid(r)
		end
	end
end

-- ── Kernel integration ────────────────────────────────────────────────
function Clump:putInKernel(kernel)
	assert(not self.anchor, "putInKernel: anchored clump cannot enter kernel")
	kernel:insertBody(self:getRootBody())
end

function Clump:removeFromKernel(kernel)
	assert(self.primitives and self:size() > 0, "removeFromKernel: empty clump")
	kernel:removeBody(self:getRootBody())
end

-- ── Sleep ─────────────────────────────────────────────────────────────
function Clump:setSleepStatus(s)
	if s ~= self.sleepStatus then
		local body = self:getRootBody()
		if s == Clump.Sim.AWAKE then
			body:resetAccumulators()
		elseif s == Clump.Sim.SLEEPING_CHECKING or s == Clump.Sim.SLEEPING_DEEPLY then
			body:setVelocity(Vector3.zero, Vector3.zero)
		end
		self.sleepStatus = s
	end
end

-- Merge `other` clump into self. All of other's primitives become children
-- of self's root, and other's body leaves the kernel. The joint `j`
-- establishes the parent-child link between the two formerly-separate
-- primitives.
function Clump:merge(other, j)
	assert(other ~= self, "merge: same clump")
	assert(j, "merge: needs joint")

	-- Identify which primitive in each clump the joint connects
	local p0, p1 = j:getPrimitive(0), j:getPrimitive(1)
	local pSelf, pOther
	if self.primitives[p0] and other.primitives[p1] then
		pSelf, pOther = p0, p1
	elseif self.primitives[p1] and other.primitives[p0] then
		pSelf, pOther = p1, p0
	else
		error("merge: joint doesn't connect self and other")
	end

	-- Detach ALL of other's primitives from other's clump
	local otherPrims = {}
	for p in pairs(other.primitives) do table.insert(otherPrims, p) end
	for _, p in ipairs(otherPrims) do
		p:setClump(nil)
		p:setClumpDepth(-1)
		p:getBody():setParent(nil)
	end
	other.primitives = {}

	-- ★ Belt-and-suspenders: force-detach pOther even if the loop missed it
	if pOther:getClump() then
		pOther:setClump(nil)
		pOther:setClumpDepth(-1)
		pOther:getBody():setParent(nil)
	end

	-- Attach the connecting primitive first
	self:addPrimitive(pOther, pSelf, j)

	-- BFS from pOther, attaching other primitives as we discover them
	local queue = { pOther }
	local idx = 1
	while idx <= #queue do
		local p = queue[idx]; idx = idx + 1
		local r = p:getFirstRigid()
		while r do
			local neighbor = r:otherPrimitive(p)
			if not neighbor:getClump() then
				local parent = nil
				local parentJoint = nil
				local r2 = neighbor:getFirstRigid()
				while r2 do
					local q = r2:otherPrimitive(neighbor)
					if self.primitives[q] then
						parent = q
						parentJoint = r2
						break
					end
					r2 = neighbor:getNextRigid(r2)
				end
				if parent then
					self:addPrimitive(neighbor, parent, parentJoint)
					table.insert(queue, neighbor)
				end
			end
			r = p:getNextRigid(r)
		end
	end

	-- Merge anchor state
	if other:getAnchored() and not self:getAnchored() then
		local a = other:removeAnchor()
		self:addAnchor(a)
	end

	-- Merge inconsistent joints
	for r in pairs(other.inconsistentJoints) do
		self.inconsistentJoints[r] = true
	end
	other.inconsistentJoints = {}

	-- Clear other
	other.anchor = nil
	other.rootPrimitive = nil
end

-- NOTE: This is NOT the C++ RunningAverage behavior. The C++ maintains
-- a running average of cofm frames over ~30 frames, and asks "is the
-- current cofm within 2% of the running average's radius?". That
-- correctly:
--   - Never sleeps a smoothly sliding part (cofm moves away from avg)
--   - Sleeps a jittering-but-stationary part (cofm stays near avg)
-- The stub below is simpler and will incorrectly sleep moving parts.
-- Replace with a proper RunningAverage port when you have one.
function Clump:calcShouldSleep()
	return false
end

function Clump:okNeighborSleep() return true end
function Clump:forceNeighborAwake() return false end

Clump.SpanLink = SpanLink

return Clump