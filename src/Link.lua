--!strict
-- Link.lua
-- Port of v8kernel/Link.h + Link.cpp
-- A Link connects a body to its parent with a parameterized transform.
-- RevoluteLink uses a single scalar (jointAngle) and rotates about Z.

local Math = require(script.Parent.Parent.util.Math)

local Link = {}
Link.__index = Link

function Link.new()
	return setmetatable({
		body = nil,
		parentCoord = CFrame.new(),
		childCoord = CFrame.new(),
		childCoordInverse = CFrame.new(),
		childInParent = CFrame.new(),
		stateIndex = 0,
	}, Link)
end

function Link:dirty()
	if self.body then
		self.body:getRoot():advanceStateIndex()
	end
end

function Link:reset(parentCoord: CFrame, childCoord: CFrame)
	self.parentCoord = parentCoord
	self.childCoord = childCoord
	self.childCoordInverse = childCoord:Inverse()
	self:dirty()
end

function Link:setBody(b)
	self.body = b
	if b then
		self.stateIndex = b:getStateIndex() - 1  -- force recompute
	end
end

function Link:getBody()
	return self.body
end

function Link:getChildInParent(): CFrame
	local parent = self.body:getParent()
	local bodyStateIndex = parent:getStateIndex()
	if self.stateIndex ~= bodyStateIndex then
		self:computeChildInParent()
		self.stateIndex = bodyStateIndex
	end
	return self.childInParent
end

-- Subclass overrides this
function Link:computeChildInParent()
	error("Link:computeChildInParent is abstract")
end

-- ═══════════════════════════════════════════════════════════════════════
-- RevoluteLink
-- ═══════════════════════════════════════════════════════════════════════
local RevoluteLink = setmetatable({}, { __index = Link })
RevoluteLink.__index = RevoluteLink

function RevoluteLink.new()
	local self = setmetatable(Link.new(), RevoluteLink)
	self.jointAngle = 0.0
	return self
end

function RevoluteLink:setJointAngle(value: number)
	self.jointAngle = value
	self:dirty()
end

function RevoluteLink:computeChildInParent()
	-- answer = rotateAboutZ(parentCoord, jointAngle) * childCoordInverse
	-- Math::rotateAboutZ(matrix, radians) rotates around Z axis.
	local cosA = math.cos(self.jointAngle)
	local sinA = math.sin(self.jointAngle)
	-- Rotation matrix for Z-rotation (row-major, for CFrame.new)
	--   [cos -sin 0]
	--   [sin  cos 0]
	--   [ 0    0  1]
	-- Multiply parentCoord * thisRotZ * childCoordInverse using CFrame arithmetic.
	local rotZ = CFrame.new(0, 0, 0, cosA, -sinA, 0, sinA, cosA, 0, 0, 0, 1)
	local rotatedParent = self.parentCoord * rotZ
	self.childInParent = rotatedParent * self.childCoordInverse
end

Link.RevoluteLink = RevoluteLink

return Link