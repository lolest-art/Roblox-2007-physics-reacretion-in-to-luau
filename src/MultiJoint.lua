
-- MultiJoint.lua
-- Port of v8world/MultiJoint.h + v8world/MutilJoint.cpp
-- Base for GlueJoint and RotateJoint. Holds up to 4 (Point, Point,
-- Connector) triples for the kernel.

local Joint = require(script.Parent.Joint)

local MultiJoint = setmetatable({}, { __index = Joint })
MultiJoint.__index = MultiJoint

function MultiJoint.newEmpty(numBreaking: number)
	local self = setmetatable(Joint.newEmpty(), MultiJoint)
	self:_init(numBreaking)
	return self
end

function MultiJoint.new(p0, p1, jointCoord0, jointCoord1, numBreaking: number)
	local self = setmetatable(Joint.new(p0, p1, jointCoord0, jointCoord1), MultiJoint)
	self:_init(numBreaking)
	return self
end

function MultiJoint:_init(numBreaking: number)
	self.numBreakingConnectors = numBreaking
	self.numConnector = 0

	self.point = {}
	self.connector = {}
	for i = 0, 7 do self.point[i] = nil end
	for i = 0, 3 do self.connector[i] = nil end

	self._putKernel = nil
end

-- ── Kernel integration ────────────────────────────────────────────────
-- Base implementation does nothing; concrete joints call
-- addToMultiJoint to register each triple.
function MultiJoint:putInKernel(kernel)
	self._putKernel = kernel
	Joint.putInKernel(self, kernel)
end

function MultiJoint:removeFromKernel()
	local kernel = self._putKernel
	self._putKernel = nil

	for i = 0, self.numConnector - 1 do
		local p0 = self.point[i * 2]
		local p1 = self.point[i * 2 + 1]
		local c  = self.connector[i]

		if kernel then
			if c then kernel:removeConnector(c) end
			if p0 then kernel:deletePoint(p0) end
			if p1 then kernel:deletePoint(p1) end
		end

		self.point[i * 2]     = nil
		self.point[i * 2 + 1] = nil
		self.connector[i]     = nil
	end
	self.numConnector = 0

	Joint.removeFromKernel(self)
end

function MultiJoint:addToMultiJoint(point0, point1, connector, kernel)
	assert(self.numConnector < 4, "MultiJoint: too many connectors")

	self.point[self.numConnector * 2]     = point0
	self.point[self.numConnector * 2 + 1] = point1
	self.connector[self.numConnector]     = connector

	kernel:insertConnector(connector)
	self.numConnector = self.numConnector + 1
end

function MultiJoint:getPoint(id: number)
	return self.point[id]
end

function MultiJoint:getConnector(id: number)
	return self.connector[id]
end

function MultiJoint:getJointK(): number
	local k0 = self:getPrimitive(0):getJointK()
	local k1 = self:getPrimitive(1):getJointK()
	return math.min(k0, k1)
end

function MultiJoint:isBroken(): boolean
	for i = 0, self.numBreakingConnectors - 1 do
		local c = self.connector[i]
		if c and c:getBroken() then return true end
	end
	return false
end

return MultiJoint