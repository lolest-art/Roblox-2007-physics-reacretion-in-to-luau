-- AABB.lua
-- Minimal axis-aligned bounding box used by Primitive:getFastFuzzyExtents,
-- SpatialHash, and collision queries.

local AABB = {}
AABB.__index = AABB

function AABB.new(min: Vector3, max: Vector3)
	return setmetatable({ min = min, max = max }, AABB)
end

function AABB:ExpandBy(amount: number)
	return AABB.new(
		self.min - Vector3.one * amount,
		self.max + Vector3.one * amount)
end

function AABB:Overlaps(other): boolean
	return self.min.X <= other.max.X and self.max.X >= other.min.X
		and self.min.Y <= other.max.Y and self.max.Y >= other.min.Y
		and self.min.Z <= other.max.Z and self.max.Z >= other.min.Z
end

function AABB:Contains(p: Vector3): boolean
	return p.X >= self.min.X and p.X <= self.max.X
		and p.Y >= self.min.Y and p.Y <= self.max.Y
		and p.Z >= self.min.Z and p.Z <= self.max.Z
end

function AABB:separatedByMoreThan(other, distance: number): boolean
	local d = Vector3.new(distance, distance, distance)
	local thisLow  = self.min - d
	local thisHigh = self.max + d

	local overlaps =
		not (thisLow.X  > other.max.X)
		and not (thisLow.Y  > other.max.Y)
		and not (thisLow.Z  > other.max.Z)
		and not (thisHigh.X < other.min.X)
		and not (thisHigh.Y < other.min.Y)
		and not (thisHigh.Z < other.min.Z)

	return not overlaps
end

return AABB