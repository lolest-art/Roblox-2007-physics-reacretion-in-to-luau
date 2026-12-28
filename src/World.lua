-- World.lua — Path B (direct clump/assembly wiring, no stages)
local Constants      = require(script.Parent.Parent.v8kernel.Constants)
local Kernel         = require(script.Parent.Parent.v8kernel.Kernel)
local JointBuilder   = require(script.Parent.JointBuilder)
local ContactManager = require(script.Parent.ContactManager)
local Clump          = require(script.Parent.Clump)
local Assembly       = require(script.Parent.Assembly)
local Primitive      = require(script.Parent.Primitive)

local World = {}
World.__index = World

World.disableEnvironmentalThrottle = false

function World.new()
	local self = setmetatable({
		primitives = {},
		joints     = {},
		contacts   = { first = nil, num = 0 },
		kernel     = Kernel.new(),
		contactManager = ContactManager.new(nil),
		worldStepId = 0,
		canThrottle = true,
		_stepLock = false,
		_jointMap = {},
	}, World)
	self.contactManager.world = self
	self.contactManager:init()
	return self
end

function World:getKernel() return self.kernel end
function World:getContactManager() return self.contactManager end

function World:assertNotInStep()
	assert(not self._stepLock, "World: operation called mid-step")
end

-- ── Primitive lifecycle ────────────────────────────────────────────────
function World:insertPrimitive(p)
	self:assertNotInStep()
	assert(not p:getClump(), "insertPrimitive: already clumped")
	assert(not p.world,    "insertPrimitive: already in world")

	table.insert(self.primitives, p)
	p.world = self

	local c = Clump.new(p)
	local a = Assembly.new(c)

	if p:getAnchor() then
		c:addAnchor(p:getAnchorObject())
	else
		a:putInKernel(self.kernel)
	end

	self.contactManager:onPrimitiveAdded(p)
	self:createJoints(p)
end

function World:removePrimitive(p)
	self:assertNotInStep()
	assert(p.world == self, "removePrimitive: wrong world")

	self:destroyJoints(p)

	local c = p:getClump()
	if c then
		local a = c:getAssembly()
		if a then
			if not c:getAnchored() then
				a:removeFromKernel()
			end
			a:removeClump(c)
		end
		if c:containsPrimitive(p) then
			c:removePrimitive(p)
		end
	end

	self.contactManager:onPrimitiveRemoved(p)

	p.world = nil
	for i, pp in ipairs(self.primitives) do
		if pp == p then
			table.remove(self.primitives, i)
			break
		end
	end
end

function World:ticklePrimitive(p) end
function World:joinAll()
	for i = 1, #self.primitives do
		self:createJoints(self.primitives[i])
	end
end

function World:onPrimitiveAddedAnchor(p)
	self:assertNotInStep()
	local c = p:getClump()
	if not c then return end
	if c:getAnchored() then return end

	local a = c:getAssembly()
	if a then a:removeFromKernel() end

	c:addAnchor(p:getAnchorObject())
end

function World:onPrimitiveRemovingAnchor(p)
	self:assertNotInStep()
	local c = p:getClump()
	if not c then return end
	if not c:getAnchored() then return end

	c:removeAnchor()

	local a = c:getAssembly()
	if a then a:putInKernel(self.kernel) end
end

function World:onPrimitiveExtentsChanged(p)
	self.contactManager:onPrimitiveExtentsChanged(p)
end
function World:onPrimitiveContactParametersChanged(p) end
function World:onPrimitiveCanSleepChanged(p) end
function World:onPrimitiveCanCollideChanged(p) end
function World:onPrimitiveGeometryTypeChanged(p)
	self.contactManager:onPrimitiveGeometryTypeChanged(p)
end

-- ── Joint lifecycle ────────────────────────────────────────────────────
function World:insertJoint(j)
	self:assertNotInStep()
	table.insert(self.joints, j)
	j:setWorld(self)

	local p0, p1 = j:getPrimitive(0), j:getPrimitive(1)
	if p0 then self:_addToJointMap(p0, j) end
	if p1 then self:_addToJointMap(p1, j) end
	if p0 and p1 then Primitive.insertEdge(j) end

	-- Rigid joint: merge the two clumps into one
	if j.isRigidJoint and j:isRigidJoint() and p0 and p1 then
		local c0 = p0:getClump()
		local c1 = p1:getClump()

		if c0 and c1 and c0 ~= c1 then
			local base, absorb
			if c0:getAnchored() and c1:getAnchored() then
				-- Both anchored: cannot merge. Mark inconsistent.
				c0:addInconsistent(j)
				c1:addInconsistent(j)
				return
			elseif c0:getAnchored() then
				base, absorb = c0, c1
			elseif c1:getAnchored() then
				base, absorb = c1, c0
			else
				local c0s, c1s = c0:size(), c1:size()
				if c0s >= c1s then
					base, absorb = c0, c1
				else
					base, absorb = c1, c0
				end
			end

			-- Remove absorb's body from kernel before merging
			local absorbAssembly = absorb:getAssembly()
			if absorbAssembly and not absorb:getAnchored() then
				absorbAssembly:removeFromKernel()
			end

			-- Merge clumps (merge detaches and re-attaches primitives)
			base:merge(absorb, j)

			-- Recycle absorbed assembly
			if absorbAssembly then
				absorbAssembly:removeClump(absorb)
				absorb:setAssembly(nil)
			end
		end
	end

	-- Put joint in kernel (joint-specific connectors, if any)
	j:putInKernel(self.kernel)
end

function World:removeJoint(j)
	self:assertNotInStep()
	for i, jj in ipairs(self.joints) do
		if jj == j then table.remove(self.joints, i); break end
	end
	local p0, p1 = j:getPrimitive(0), j:getPrimitive(1)
	if p0 then self:_removeFromJointMap(p0, j) end
	if p1 then self:_removeFromJointMap(p1, j) end
	if p0 and p1 then Primitive.removeEdge(j) end

	-- Rigid joint removal: try to keep the clump intact or split it
	if j.isRigidJoint and j:isRigidJoint() and p0 and p1 then
		local c = p0:getClump()
		if c and c == p1:getClump() then
			local ClumpModule = require(script.Parent.Clump)
			local SpanLink    = ClumpModule.SpanLink

			-- Is the joint in the spanning tree?
			local prim = SpanLink.isSpanningJoint(j)
			if prim then
				-- Try to reconnect via another rigid joint
				if not c:spanningTreeAdjust(j) then
					-- Cannot reconnect: split the clump into two
					self:_splitClump(c, j)
				end
			end
			-- If joint wasn't spanning (redundant cycle edge), clump stays intact.
		end
	end

	j:removeFromKernel()
	j:setWorld(nil)
end

-- Split a clump into two by removing joint `removingJoint`, when
-- spanningTreeAdjust couldn't reconnect. Each side becomes its own clump.
function World:_splitClump(c, removingJoint)
	local p0 = removingJoint:getPrimitive(0)
	local p1 = removingJoint:getPrimitive(1)
	local rootA = c:getRootPrimitive()

	-- BFS from a start primitive, skipping `skip` joint
	local function bfs(startPrim, skip)
		local side = {}
		local queue = { startPrim }
		local visited = { [startPrim] = true }
		side[startPrim] = true
		local idx = 1
		while idx <= #queue do
			local p = queue[idx]; idx = idx + 1
			local r = p:getFirstRigid()
			while r do
				if r ~= skip then
					local other = r:otherPrimitive(p)
					if c.primitives[other] and not visited[other] then
						visited[other] = true
						side[other] = true
						table.insert(queue, other)
					end
				end
				r = p:getNextRigid(r)
			end
		end
		return side
	end

	local sideA = bfs(p0, removingJoint)
	local sideB = {}
	for p in pairs(c.primitives) do
		if not sideA[p] then sideB[p] = true end
	end

	-- Destroy old assembly
	local oldAssembly = c:getAssembly()
	if oldAssembly then
		oldAssembly:removeFromKernel()
		oldAssembly:removeClump(c)
	end

	-- Preserve anchor state
	local wasAnchored = c:getAnchored()
	local oldAnchor = wasAnchored and c:removeAnchor() or nil

	-- Clear old clump
	for p in pairs(c.primitives) do
		p:setClump(nil)
		p:setClumpDepth(-1)
		p:getBody():setParent(nil)
	end
	c.primitives = {}
	c.rootPrimitive = nil

	-- Build a new clump from a side, rooted at rootA if present
	local function buildClump(side)
		local prims = {}
		for p in pairs(side) do table.insert(prims, p) end
		if #prims == 0 then return nil end

		local root
		for _, p in ipairs(prims) do
			if p == rootA then root = p; break end
		end
		if not root then root = prims[1] end

		local newC = Clump.new(root)
		local queue = { root }
		local visited = { [root] = true }
		local idx = 1
		while idx <= #queue do
			local p = queue[idx]; idx = idx + 1
			local r = p:getFirstRigid()
			while r do
				if r ~= removingJoint then
					local other = r:otherPrimitive(p)
					if side[other] and not visited[other] then
						visited[other] = true
						newC:addPrimitive(other, p, r)
						table.insert(queue, other)
					end
				end
				r = p:getNextRigid(r)
			end
		end
		return newC
	end

	local newA = buildClump(sideA)
	local newB = buildClump(sideB)

	-- Attach old anchor to whichever side still contains the old root
	if wasAnchored and oldAnchor then
		if newA and newA.rootPrimitive == rootA then
			newA:addAnchor(oldAnchor)
		elseif newB and newB.rootPrimitive == rootA then
			newB:addAnchor(oldAnchor)
		else
			-- Fallback: attach to whichever new clump exists
			if newA then newA:addAnchor(oldAnchor)
			elseif newB then newB:addAnchor(oldAnchor) end
		end
	end

	-- Rebuild assemblies, re-insert bodies into kernel unless anchored
	local function wire(c2)
		if not c2 then return end
		local a2 = Assembly.new(c2)
		if not c2:getAnchored() then
			a2:putInKernel(self.kernel)
		end
	end

	wire(newA)
	wire(newB)
end

function World:_addToJointMap(p, j)
	if not self._jointMap[p] then self._jointMap[p] = {} end
	self._jointMap[p][j] = true
end
function World:_removeFromJointMap(p, j)
	if self._jointMap[p] then self._jointMap[p][j] = nil end
end

function World:onJointPrimitiveNulling(j, p) end
function World:onJointPrimitiveSet(j, p) end

-- ── Contact lifecycle ──────────────────────────────────────────────────
function World:insertContact(c)
	c:putInKernel(self.kernel)

	if self.contacts.first then
		self.contacts.first.prev = c
	end
	c.next = self.contacts.first
	c.prev = nil
	self.contacts.first = c
	self.contacts.num = self.contacts.num + 1

	Primitive.insertEdge(c)
end

function World:destroyContact(c)
	if not c then return end

	if c.prev then c.prev.next = c.next end
	if c.next then c.next.prev = c.prev end
	if self.contacts.first == c then self.contacts.first = c.next end
	self.contacts.num = self.contacts.num - 1

	Primitive.removeEdge(c)
	c:removeFromKernel()
end

-- ── createJoints / destroyJoints ───────────────────────────────────────
function World:createJoints(p)
	self:assertNotInStep()
	local pExtents = p:getFastFuzzyExtents()
	for _, other in ipairs(self.primitives) do
		if other ~= p then
			local otherExtents = other:getFastFuzzyExtents()
			if not pExtents:separatedByMoreThan(otherExtents, 0.05) then
				if not self:findJointBetween(p, other) then
					local j = JointBuilder.canJoin(p, other)
					if j then self:insertJoint(j) end
				end
			end
		end
	end
end

function World:destroyJoints(p)
	self:assertNotInStep()
	local toRemove = {}
	local map = self._jointMap[p]
	if map then for j in pairs(map) do table.insert(toRemove, j) end end
	for _, j in ipairs(toRemove) do self:removeJoint(j) end
end

function World:findJointBetween(p0, p1)
	for _, j in ipairs(self.joints) do
		local a, b = j:getPrimitive(0), j:getPrimitive(1)
		if (a == p0 and b == p1) or (a == p1 and b == p0) then return j end
	end
	return nil
end

-- ── Step ──────────────────────────────────────────────────────────────
function World:step(desiredInterval: number)
	self:assertNotInStep()
	assert(desiredInterval > 0.01 and desiredInterval < 0.1,
		"World:step interval out of range")

	local worldStepsPerUiStep = Constants.worldStepsPerUiStep()
	local worldDt = Constants.worldDt()
	local numSteps = math.max(1, math.floor(desiredInterval / worldDt + 0.5))

	for _ = 1, numSteps do
		local uiStepId = math.floor(self.worldStepId / worldStepsPerUiStep)

		if self.worldStepId % worldStepsPerUiStep == 0 then
			self:doBreakJoints()
			self:stepUi(uiStepId)
		end

		self.contactManager:stepWorld(uiStepId)
		self.kernel:stepWorld(self.worldStepId, uiStepId, false)

		for _, p in ipairs(self.primitives) do
			local cf = p:getBody():getPV()
			if p.part.CFrame ~= cf then
				p.part.CFrame = cf
			end
		end

		self.worldStepId = self.worldStepId + 1
	end
end

function World:stepUi(uiStepId)
	for _, j in ipairs(self.joints) do
		if j.stepUi then j:stepUi(uiStepId) end
	end
end

function World:doBreakJoints()
	local toRemove = {}
	for _, j in ipairs(self.joints) do
		if j.isBreakable and j:isBreakable() and j:isBroken() then
			table.insert(toRemove, j)
		end
	end
	for _, j in ipairs(toRemove) do self:removeJoint(j) end
end

return World