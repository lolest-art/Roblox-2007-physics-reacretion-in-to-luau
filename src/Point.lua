
-- Point.lua
-- Port of v8kernel/Point.h + Point.cpp
-- A contact point: a position on a body, stored both as local offset
-- and world position. Accumulates force, then hands it to the body.
-- Points are pooled (via Kernel:newPoint) so shared corners of a joint
-- don't duplicate force accumulation.

local Point = {}
Point.__index = Point

function Point.new(body)
	return setmetatable({
		numOwners = 1,
		body = body,
		localPos = Vector3.zero,
		worldPos = Vector3.zero,
		force = Vector3.zero,
		kernelIndex = -1,
	}, Point)
end

-- Recompute world position from body PV (called once per kernel substep)
function Point:step()
	local cf = self.body:getPV()
	self.worldPos = cf:PointToWorldSpace(self.localPos)
	self.force = Vector3.zero
end

-- Hand accumulated force to the body (called once per kernel substep,
-- after all connectors have accumulated)
function Point:forceToBody()
	self.body:accumulateForce(self.force, self.worldPos)
end

function Point:setWorldPos(worldPos: Vector3)
	self.worldPos = worldPos
	local cf = self.body:getPV()
	self.localPos = cf:PointToObjectSpace(worldPos)
end

function Point:accumulateForce(f: Vector3)
	self.force = self.force + f
end

function Point:getWorldPos(): Vector3
	return self.worldPos
end

function Point:getBody()
	return self.body
end

function Point:getKernelIndex(): number return self.kernelIndex end
function Point:setKernelIndex(i: number) self.kernelIndex = i end

-- Pooling helper: two points represent the same physical point iff
-- same body AND same local offset.
function Point.sameBodyAndOffset(p1, p2): boolean
	return p1.body == p2.body and p1.localPos == p2.localPos
end

return Point