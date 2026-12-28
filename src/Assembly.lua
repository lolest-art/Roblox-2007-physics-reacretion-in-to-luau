-- Assembly.lua
-- Port of v8world/Assembly.h + Assembly.cpp
-- An Assembly is a group of Clumps connected by motors. Only the root
-- clump's body enters the kernel; other clumps' bodies are children of it.
-- Assembly is IPipelined (putInKernel / removeFromKernel / getKernel).

local IPipelined = require(script.Parent.IPipelined)
local Primitive  = require(script.Parent.Primitive)

local Assembly = setmetatable({}, { __index = IPipelined })
Assembly.__index = Assembly

Assembly.Sim = {
	AWAKE            = 3,
	SLEEPING_CHECKING = 4,
	SLEEPING_DEEPLY   = 5,
}

function Assembly.new(root)
	local self = setmetatable(IPipelined.new(), Assembly)
	self.rootClump          = root
	self.clumps             = {}
	self.internalEdges      = {}
	self.externalEdges      = {}
	self.motors             = {}
	self.inconsistentMotors = {}
	self.mechanism          = nil
	self.sleepCount         = 0
	self:_insertClump(root)
	return self
end

function Assembly:_insertClump(c)
	assert(not self.clumps[c])
	self.clumps[c] = true
	c:setAssembly(self)
end

function Assembly:addClump(c, m)
	self:_insertClump(c)
	local p = (m:getPrimitive(0):getClump() == c) and m:getPrimitive(0) or m:getPrimitive(1)
	local other = m:otherPrimitive(p)
	c:getRootPrimitive():getBody():setParent(other:getBody())
	table.insert(self.motors, m)
end

function Assembly:removeClump(c)
	if c == self.rootClump then self.rootClump = nil end
	c:setAssembly(nil)
	local rootPrim = c:getRootPrimitive()
	if rootPrim then
		rootPrim:getBody():setParent(nil)
	end
	self.clumps[c] = nil
end

function Assembly:removeMotor(m)
	for i, mm in ipairs(self.motors) do
		if mm == m then table.remove(self.motors, i); return end
	end
end

function Assembly:addInconsistentMotor(m) self.inconsistentMotors[m] = true end
function Assembly:removeInconsistentMotor(m) self.inconsistentMotors[m] = nil end
function Assembly:getInconsistentMotors() return self.inconsistentMotors end
function Assembly:getMotors() return self.motors end
function Assembly:numMotors() return #self.motors end

-- ── Kernel integration ────────────────────────────────────────────────
-- Path B: no stage chain. `currentStage` is set directly to the kernel
-- instead of walking IPipelined stages. The body enters via the clump.

function Assembly:putInKernel(kernel)
	assert(kernel, "putInKernel: nil kernel")
	assert(not self.currentStage, "putInKernel: already in kernel")
	self.currentStage = kernel
	self.rootClump:putInKernel(kernel)
end

function Assembly:removeFromKernel()
	assert(self.currentStage, "removeFromKernel: not in kernel")
	local kernel = self.currentStage
	self.rootClump:removeFromKernel(kernel)
	self.currentStage = nil
end

-- ── Accessors ──────────────────────────────────────────────────────────
function Assembly:getMainPrimitive() return self.rootClump:getRootPrimitive() end
function Assembly:getRootClump() return self.rootClump end
function Assembly:getClumps() return self.clumps end
function Assembly:getAnchored() return self.rootClump:getAnchored() end
function Assembly:getSleepStatus() return self.rootClump:getSleepStatus() end
function Assembly:setSleepStatus(s) self.rootClump:setSleepStatus(s) end
function Assembly:getDof() return self:getAnchored() and 0 or 6 end
function Assembly:moving()
	return not self:getAnchored() and self:getSleepStatus() == Assembly.Sim.AWAKE
end

function Assembly:getCanSleep()
	return not Primitive.disableSleep and self.rootClump:getCanSleep() and #self.motors == 0
end

function Assembly:getSleepCount() return self.sleepCount end
function Assembly:setSleepCount(c) self.sleepCount = c end
function Assembly:incrementSleepCount() self.sleepCount = self.sleepCount + 1 end

function Assembly:getMechanism() return self.mechanism end
function Assembly:setMechanism(m) self.mechanism = m end

function Assembly:calcShouldSleep() return self.rootClump:calcShouldSleep() end
function Assembly:okNeighborSleep() return self.rootClump:okNeighborSleep() end
function Assembly:forceNeighborAwake() return self.rootClump:forceNeighborAwake() end

function Assembly:onPrimitiveCanSleepChanged(p)
	self.rootClump:onPrimitiveCanSleepChanged(p)
end

-- ── Edge tracking ─────────────────────────────────────────────────────
function Assembly:addExternalEdge(e) self.externalEdges[e] = true end
function Assembly:removeExternalEdge(e) self.externalEdges[e] = nil end
function Assembly:addInternalEdge(e) self.internalEdges[e] = true end
function Assembly:removeInternalEdge(e) self.internalEdges[e] = nil end
function Assembly:containsExternalEdge(e) return self.externalEdges[e] == true end
function Assembly:containsInternalEdge(e) return self.internalEdges[e] == true end

function Assembly:getExternalEdges() return self.externalEdges end
function Assembly:getInternalEdges() return self.internalEdges end

function Assembly:otherAssembly(e)
	local a0 = e:getPrimitive(0):getAssembly()
	local a1 = e:getPrimitive(1):getAssembly()
	if a0 ~= self then return a0 else return a1 end
end

function Assembly:stepUi(uiStepId)
	for _, m in ipairs(self.motors) do m:stepUi(uiStepId) end
end

function Assembly:notifyMoved()
	for c in pairs(self.clumps) do
		for p in pairs(c.primitives) do
			if p.owner then p.owner:notifyMoved() end
		end
	end
end

function Assembly:forEachPrimitive(fn)
	for c in pairs(self.clumps) do
		for p in pairs(c.primitives) do fn(p) end
	end
end

return Assembly