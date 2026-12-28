
-- Kernel.lua
-- Port of v8kernel/Kernel.h + Kernel.cpp
-- Owns the body/point/connector lists and runs the substep loop.
-- Points are pooled: calling newPoint on an existing (body, localPos)
-- returns the shared instance with refcount bumped.

local Constants = require(script.Parent.Constants)
local Point     = require(script.Parent.Point)
local Connector = require(script.Parent.Connector)

local Kernel = {}
Kernel.__index = Kernel

function Kernel.new()
	return setmetatable({
		bodies = {},
		points = {},
		connectors = {},
		connectors2ndPass = {},
		realTimeConnectors = {},
		inStepCode = false,
	}, Kernel)
end

-- ── Body registry ──────────────────────────────────────────────────────
function Kernel:insertBody(b)
	assert(not self.inStepCode, "insertBody in step")
	table.insert(self.bodies, b)
	b:setKernelIndex(#self.bodies - 1)  -- C++-style 0-indexed
end

function Kernel:removeBody(b)
	assert(not self.inStepCode, "removeBody in step")
	local idx = b:getKernelIndex() + 1  -- back to Luau 1-indexed
	if idx >= 1 and idx <= #self.bodies then
		self.bodies[idx] = self.bodies[#self.bodies]
		self.bodies[#self.bodies] = nil
		-- Fix up the moved body's index
		local moved = self.bodies[idx]
		if moved then moved:setKernelIndex(idx - 1) end
	end
	b:setKernelIndex(-1)
end

function Kernel:numBodies(): number return #self.bodies end

-- ── Point registry (with pooling) ─────────────────────────────────────
function Kernel:newPoint(body, worldPos: Vector3)
	assert(not self.inStepCode, "newPoint in step")

	local nPoint = Point.new(body)
	nPoint:setWorldPos(worldPos)

	-- Search for an existing point with the same (body, localPos)
	for _, existing in ipairs(self.points) do
		if Point.sameBodyAndOffset(nPoint, existing) then
			existing.numOwners = existing.numOwners + 1
			return existing
		end
	end

	table.insert(self.points, nPoint)
	nPoint:setKernelIndex(#self.points - 1)
	return nPoint
end

function Kernel:deletePoint(p)
	assert(not self.inStepCode, "deletePoint in step")
	if not p then return end

	p.numOwners = p.numOwners - 1
	if p.numOwners == 0 then
		local idx = p:getKernelIndex() + 1
		if idx >= 1 and idx <= #self.points then
			self.points[idx] = self.points[#self.points]
			self.points[#self.points] = nil
			local moved = self.points[idx]
			if moved then moved:setKernelIndex(idx - 1) end
		end
		p:setKernelIndex(-1)
	end
end

function Kernel:numPoints(): number return #self.points end

-- ── Connector registry ────────────────────────────────────────────────
function Kernel:insertConnector(c)
	assert(not self.inStepCode, "insertConnector in step")
	table.insert(self.connectors, c)
	c:setKernelIndex(#self.connectors - 1)
end

function Kernel:removeConnector(c)
	assert(not self.inStepCode, "removeConnector in step")
	-- Reset throttling cache (C++ does this)
	self.realTimeConnectors = {}

	local idx = c:getKernelIndex() + 1
	if idx >= 1 and idx <= #self.connectors then
		self.connectors[idx] = self.connectors[#self.connectors]
		self.connectors[#self.connectors] = nil
		local moved = self.connectors[idx]
		if moved then moved:setKernelIndex(idx - 1) end
	end
	c:setKernelIndex(-1)
end

function Kernel:insertConnector2ndPass(c)
	assert(not self.inStepCode, "insertConnector2ndPass in step")
	table.insert(self.connectors2ndPass, c)
	c:setKernelIndex(#self.connectors2ndPass - 1)
end

function Kernel:removeConnector2ndPass(c)
	assert(not self.inStepCode, "removeConnector2ndPass in step")
	local idx = c:getKernelIndex() + 1
	if idx >= 1 and idx <= #self.connectors2ndPass then
		self.connectors2ndPass[idx] = self.connectors2ndPass[#self.connectors2ndPass]
		self.connectors2ndPass[#self.connectors2ndPass] = nil
		local moved = self.connectors2ndPass[idx]
		if moved then moved:setKernelIndex(idx - 1) end
	end
	c:setKernelIndex(-1)
end

function Kernel:numConnectors(): number return #self.connectors end

-- ── The 19-substep loop ───────────────────────────────────────────────
function Kernel:stepWorld(worldStepId: number, uiStepId: number, throttling: boolean)
	assert(not self.inStepCode, "Kernel.stepWorld in step")
	self.inStepCode = true

	local dt = Constants.kernelDt()
	local kernelSteps = Constants.kernelStepsPerWorldStep()

	-- If throttling, only step real-time connectors (those that can't be throttled)
	if throttling then
		self.realTimeConnectors = {}
		for _, c in ipairs(self.connectors) do
			if not c:canThrottle() then
				table.insert(self.realTimeConnectors, c)
			end
		end
	end

	for _ = 1, kernelSteps do
		-- 1. Update world position of every point
		for _, p in ipairs(self.points) do
			p:step()
		end

		-- 2. Compute force from every connector
		if throttling then
			for _, c in ipairs(self.realTimeConnectors) do
				c:computeForce(dt, throttling)
			end
		else
			for _, c in ipairs(self.connectors) do
				c:computeForce(dt, throttling)
			end
		end

		-- 3. Hand accumulated forces to bodies
		for _, p in ipairs(self.points) do
			p:forceToBody()
		end

		-- 4. Second-pass connectors
		for _, c in ipairs(self.connectors2ndPass) do
			c:computeForce(dt, throttling)
		end

		-- 5. Integrate every body
		for _, b in ipairs(self.bodies) do
			b:step(dt, throttling)
		end
	end

	self.inStepCode = false
end

-- ── Energy ────────────────────────────────────────────
function Kernel:connectorSpringEnergy(): number
	local total = 0
	for _, c in ipairs(self.connectors) do
		total = total + c:potentialEnergy()
	end
	return total
end

function Kernel:bodyKineticEnergy(): number
	local total = 0
	for _, b in ipairs(self.bodies) do
		total = total + b:kineticEnergy()
	end
	return total
end

return Kernel