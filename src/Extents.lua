
-- Extents.lua
-- Port of util/Extents.h + util/Extents.cpp
-- Represented as { low: Vector3, high: Vector3 }.

local NormalId = require(script.Parent.NormalId)
local Math = require(script.Parent.Math)
local Plane = require(script.Parent.Parent.G3D.Plane)

local Extents = {}
Extents.__index = Extents

function Extents.new(low: Vector3, high: Vector3)
	return setmetatable({ low = low, high = high }, Extents)
end

-- Default ctor: low = +inf, high = -inf ("negative infinite" / contains nothing)
function Extents.empty()
	return Extents.new(
		Vector3.new(math.huge, math.huge, math.huge),
		Vector3.new(-math.huge, -math.huge, -math.huge)
	)
end

function Extents.fromCenterCorner(center: Vector3, corner: Vector3)
	return Extents.new(center - corner, center + corner)
end

function Extents:min(): Vector3 return self.low end
function Extents:max(): Vector3 return self.high end

function Extents:size(): Vector3 return self.high - self.low end
function Extents:center(): Vector3 return (self.high + self.low) * 0.5 end

function Extents:getCorner(i: number): Vector3
	-- C++: low[0 + 3*(i/4)], low[1 + 3*(i/2 % 2)], low[2 + 3*(i % 2)]
	local a = Math.vget(self.low, 0 + 3 * math.floor(i / 4))
	local b = Math.vget(self.low, 1 + 3 * (math.floor(i / 2) % 2))
	local c = Math.vget(self.low, 2 + 3 * (i % 2))
	return Vector3.new(a, b, c)
end

function Extents:getFaceCorners(faceId: number): (Vector3, Vector3, Vector3, Vector3)
	local lo, hi = self.low, self.high
	if faceId == NormalId.NORM_X then
		return Vector3.new(hi.X, lo.Y, lo.Z), Vector3.new(hi.X, hi.Y, lo.Z),
			Vector3.new(hi.X, hi.Y, hi.Z), Vector3.new(hi.X, lo.Y, hi.Z)
	elseif faceId == NormalId.NORM_Y then
		return Vector3.new(lo.X, hi.Y, lo.Z), Vector3.new(lo.X, hi.Y, hi.Z),
			Vector3.new(hi.X, hi.Y, hi.Z), Vector3.new(hi.X, hi.Y, lo.Z)
	elseif faceId == NormalId.NORM_Z then
		return Vector3.new(lo.X, lo.Y, hi.Z), Vector3.new(hi.X, lo.Y, hi.Z),
			Vector3.new(hi.X, hi.Y, hi.Z), Vector3.new(lo.X, hi.Y, hi.Z)
	elseif faceId == NormalId.NORM_X_NEG then
		return Vector3.new(lo.X, lo.Y, lo.Z), Vector3.new(lo.X, lo.Y, hi.Z),
			Vector3.new(lo.X, hi.Y, hi.Z), Vector3.new(lo.X, hi.Y, lo.Z)
	elseif faceId == NormalId.NORM_Y_NEG then
		return Vector3.new(lo.X, lo.Y, lo.Z), Vector3.new(hi.X, lo.Y, lo.Z),
			Vector3.new(hi.X, lo.Y, hi.Z), Vector3.new(lo.X, lo.Y, hi.Z)
	else
		return Vector3.new(lo.X, lo.Y, lo.Z), Vector3.new(lo.X, hi.Y, lo.Z),
			Vector3.new(hi.X, hi.Y, lo.Z), Vector3.new(hi.X, lo.Y, lo.Z)
	end
end

function Extents:faceCenter(faceId: number): Vector3
	local v = self:center()
	local axis = faceId % 3
	local component = (faceId < NormalId.NORM_X_NEG) and Math.vget(self.high, axis)
		or  Math.vget(self.low, axis)
	return Math.vset(v, axis, component)
end

function Extents:contains(p: Vector3): boolean
	return p.X >= self.low.X and p.Y >= self.low.Y and p.Z >= self.low.Z
		and p.X <= self.high.X and p.Y <= self.high.Y and p.Z <= self.high.Z
end

function Extents:fuzzyContains(p: Vector3, slop: number): boolean
	return p.X >= self.low.X - slop and p.Y >= self.low.Y - slop and p.Z >= self.low.Z - slop
		and p.X <= self.high.X + slop and p.Y <= self.high.Y + slop and p.Z <= self.high.Z + slop
end

function Extents:overlapsOrTouches(other): boolean
	return not (self.low.X > other.high.X)
		and not (self.low.Y > other.high.Y)
		and not (self.low.Z > other.high.Z)
		and not (self.high.X < other.low.X)
		and not (self.high.Y < other.low.Y)
		and not (self.high.Z < other.low.Z)
end

function Extents:separatedByMoreThan(other, distance: number): boolean
	local dv = Vector3.new(distance, distance, distance)
	local thisLow  = self.low - dv
	local thisHigh = self.high + dv
	-- overlap test against other without constructing a temp Extents
	return (thisLow.X > other.high.X)
		or (thisLow.Y > other.high.Y)
		or (thisLow.Z > other.high.Z)
		or (thisHigh.X < other.low.X)
		or (thisHigh.Y < other.low.Y)
		or (thisHigh.Z < other.low.Z)
end

function Extents:unionWith(other)
	self.low  = self.low:Min(other.low)
	self.high = self.high:Max(other.high)
end

function Extents:expand(f: number)
	self.low  = self.low  - Vector3.new(f, f, f)
	self.high = self.high + Vector3.new(f, f, f)
end

function Extents:getPlane(normalId: number)
	return Plane.newFromNormalPoint(
		NormalId.normalIdToVector3(normalId),
		self:faceCenter(normalId)
	)
end

-- Returns a NEW world-space Extents (does not mutate `self`).
function Extents:toWorldSpace(localCF: CFrame): any
	local minC = Vector3.new(math.huge, math.huge, math.huge)
	local maxC = Vector3.new(-math.huge, -math.huge, -math.huge)
	for i = 0, 7 do
		local w = localCF:PointToWorldSpace(self:getCorner(i))
		minC = minC:Min(w)
		maxC = maxC:Max(w)
	end
	return Extents.new(minC, maxC)
end

function Extents:closestFace(point: Vector3): number
	-- Port of Extents::closestFace (preserve the "bruh" ordering!)
	local faceId = NormalId.NORM_X

	local hy = math.abs(point.Y - self.high.Y)
	local hz = math.abs(point.Z - self.high.Z)
	local lx = math.abs(point.X - self.low.X)
	local ly = math.abs(point.Y - self.low.Y)
	local lz = math.abs(point.Z - self.low.Z)

	local hx = math.abs(point.X - self.high.X)
	if hx > hy then faceId = NormalId.NORM_Y
	else hy = hx end

	if hz < hy then hy = hz; faceId = NormalId.NORM_Z end
	if lx < hy then hy = lx; faceId = NormalId.NORM_X_NEG end
	if ly < hy then hy = ly; faceId = NormalId.NORM_Y_NEG end
	if lz < hy then faceId = NormalId.NORM_Z_NEG end

	return faceId
end

-- Static convenience
function Extents.vv(v0: Vector3, v1: Vector3)
	return Extents.new(v0:Min(v1), v0:Max(v1))
end

return Extents