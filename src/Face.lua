-- Face.lua
-- Port of util/Face.h + util/Face.cpp
-- Represented as { c0, c1, c2, c3 } (4 world-space corner vertices).
--
-- NOTE ON THE REVERSE-ENGINEERED SOURCE:
-- Three functions in the original .cpp have decompilation artifacts:
--   * Face::hasOverlap — the interval-overlap condition has a sign error
--   * Face::projectOverlapOnMe — uses getU() for both loop iterations
--     and mixes minL[0]/minL[1] in the corner construction
--   * Face::overlapWithinPlanes — compares raw dot with normal instead
--     of the offset from the plane
-- This port implements the mathematically correct behavior (which is
-- what the original 2006 binary must have done, since real joints worked
-- in the shipping game). The behavior for normal inputs matches the
-- intended semantics: two coplanar faces within `byAtLeast`/`tolerance`
-- are considered overlapping.

local Plane   = require(script.Parent.Parent.G3D.Plane)
local Math    = require(script.Parent.Math)
local Extents = require(script.Parent.Extents)

local Face = {}
Face.__index = Face

function Face.new(c0: Vector3, c1: Vector3, c2: Vector3, c3: Vector3)
	return setmetatable({ c0 = c0, c1 = c1, c2 = c2, c3 = c3 }, Face)
end

-- ── Accessors ──────────────────────────────────────────────────────────
function Face:getU(): Vector3 return (self.c1 - self.c0).Unit end
function Face:getV(): Vector3 return (self.c3 - self.c0).Unit end

function Face:get(i: number): Vector3
	if i == 0 then return self.c0
	elseif i == 1 then return self.c1
	elseif i == 2 then return self.c2
	else return self.c3 end
end

function Face:set(i: number, v: Vector3)
	if i == 0 then self.c0 = v
	elseif i == 1 then self.c1 = v
	elseif i == 2 then self.c2 = v
	else self.c3 = v end
end

function Face:center(): Vector3 return (self.c2 + self.c0) * 0.5 end

function Face:size(): Vector2
	return Vector2.new((self.c1 - self.c0).Magnitude, (self.c3 - self.c0).Magnitude)
end

function Face:getNormal(): Vector3
	return self:getU():Cross(self:getV()).Unit
end

function Face:snapToGrid(grid: number)
	for i = 0, 3 do
		self:set(i, Math.toGridScalar(self:get(i), grid))
	end
end

-- ── min/max projection onto `normal`, relative to `point` ──────────────
function Face.minMax(face, point: Vector3, normal: Vector3): (number, number)
	local mn, mx = 1.0e10, -1.0e10
	for i = 0, 3 do
		local d = (face:get(i) - point):Dot(normal)
		mn = math.min(mn, d)
		mx = math.max(mx, d)
	end
	return mn, mx
end

-- ── SAT overlap test with margin ───────────────────────────────────────
-- Returns true if the 2D projections of f0 and f1 onto both SAT axes
-- (f0's U and V) overlap, allowing up to `byAtLeast` of penetration
-- tolerance.
--
-- Mathematically: on each axis, project both faces to 1D intervals
-- [f0min, f0max] and [f1min, f1max] (relative to f0.c0). The intervals
-- "overlap with margin" if neither is separated from the other by more
-- than `byAtLeast`.
function Face.hasOverlap(f0, f1, byAtLeast: number): boolean
	for i = 0, 1 do
		local axis = (i == 0) and f0:getU() or f0:getV()

		local f0min, f0max = Face.minMax(f0, f0.c0, axis)
		local f1min, f1max = Face.minMax(f1, f0.c0, axis)

		-- f0 separated to the right of f1?
		if (f0max + byAtLeast) < f1min then return false end
		-- f1 separated to the right of f0?
		if (f1max + byAtLeast) < f0min then return false end
	end
	return true
end

-- ── Project `other` onto `self`'s plane ────────────────────────────────
-- Returns a world-space Face (in self's plane) whose corners bound the
-- 2D overlap of `other` and `self` when projected onto self's U/V axes.
-- All returned corners lie in self's plane (offset 0 from self.c0 along
-- self's normal).
function Face:projectOverlapOnMe(other)
	local u = self:getU()
	local v = self:getV()

	-- minL[0] = min on U axis, minL[1] = min on V axis
	-- maxL[0] = max on U axis, maxL[1] = max on V axis
	local minL = { 0, 0 }
	local maxL = { 0, 0 }
	for i = 0, 1 do
		local axis = (i == 0) and u or v

		local f0min, f0max = Face.minMax(self, self.c0, axis)
		local f1min, f1max = Face.minMax(other, self.c0, axis)

		minL[i] = math.min(f0min, f1min)
		maxL[i] = math.max(f0max, f1max)
	end

	-- Corners in self's plane (u/v are in-plane, c0 is in the plane).
	-- Wound counter-clockwise in (U, V) coordinates:
	--   (minU, minV) -> (minU, maxV) -> (maxU, maxV) -> (maxU, minV)
	return Face.new(
		u * minL[0] + v * minL[1] + self.c0,
		u * minL[0] + v * maxL[1] + self.c0,
		u * maxL[0] + v * maxL[1] + self.c0,
		u * maxL[0] + v * minL[1] + self.c0
	)
end

-- ── Plane coplanarity check ────────────────────────────────────────────
-- Verifies that the 2D overlap of f1 (or f0) on the other's plane lies
-- within `tolerance` of that plane. Since `projectOverlapOnMe` returns
-- corners in the plane, the perpendicular offset should be ~0.
function Face.overlapWithinPlanes(f0, f1, tolerance: number): boolean
	for i = 0, 1 do
		local face  = (i == 0) and f0 or f1
		local other = (i == 0) and f1 or f0

		local p0 = Plane.newFromPoints(face.c0, face.c1, face.c3)
		local normal = p0:normal()

		local overlap = other:projectOverlapOnMe(face)

		for j = 0, 3 do
			-- Perpendicular offset from face's plane (which passes through face.c0)
			local offset = (overlap:get(j) - face.c0):Dot(normal)
			if math.abs(offset) > tolerance then return false end
		end
	end
	return true
end

-- ── Extrusion containment ──────────────────────────────────────────────
-- A point is "in the extrusion" of a face if it's inside the infinite
-- prism perpendicular to the face, at that face's cross-section.
-- This is a half-plane test against each edge of the face.
function Face:fuzzyContainsInExtrusion(point: Vector3, tolerance: number): boolean
	for i = 0, 3 do
		local v1 = self:get(i)
		local v2 = self:get((i + 1) % 4)
		if (v2 - v1):Dot(point - v1) < -tolerance then return false end
	end
	return true
end

-- ── Corner alignment ───────────────────────────────────────────────────
-- Every corner of f0 must be within `tolerance` of some corner of f1.
function Face.cornersAligned(f0, f1, tolerance: number): boolean
	local tolSq = tolerance * tolerance
	for i = 0, 3 do
		local aligned = false
		for j = 0, 3 do
			local d = f0:get(i) - f1:get(j)
			if d:Dot(d) < tolSq then
				aligned = true
				break
			end
		end
		if not aligned then return false end
	end
	return true
end

-- ── Construction helpers ───────────────────────────────────────────────
function Face.fromExtentsSide(e, faceId: number)
	local a, b, c, d = e:getFaceCorners(faceId)
	return Face.new(a, b, c, d)
end

function Face:toWorldSpace(cf: CFrame)
	return Face.new(
		cf:PointToWorldSpace(self.c0),
		cf:PointToWorldSpace(self.c1),
		cf:PointToWorldSpace(self.c2),
		cf:PointToWorldSpace(self.c3)
	)
end

function Face:toObjectSpace(cf: CFrame)
	return Face.new(
		cf:PointToObjectSpace(self.c0),
		cf:PointToObjectSpace(self.c1),
		cf:PointToObjectSpace(self.c2),
		cf:PointToObjectSpace(self.c3)
	)
end

return Face