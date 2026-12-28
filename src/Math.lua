-- Math.lua
-- The subset of RBX::Math used by joints, faces, extents, and Primitive.
-- Constants match util/Math.h exactly (32-bit float literals).
-- iRound matches G3D 6.09: floor(x + 0.5) (no ties-to-even).

local NormalId = require(script.Parent.NormalId)
local Matrix3  = require(script.Parent.Parent.G3D.Matrix3)

local Math = {}

-- ── Constants (match util/Math.h: 32-bit float literals) ────────────────
Math.PI     = 3.1415927
Math.PI_HALF = 1.5707964
Math.TWO_PI = 6.283185

function Math.inf(): number return math.huge end

-- ── Scalar helpers ──────────────────────────────────────────────────────
-- G3D 6.09: iRound(x) = (int)floor(x + 0.5) — i.e. ties go to +inf, NOT to even.
function Math.iRound(x: number): number
	return math.floor(x + 0.5)
end

function Math.sign(x: number): number
	if x > 0 then return 1 elseif x < 0 then return -1 else return 0 end
end

function Math.square(x: number): number return x * x end
function Math.rsqrt(x: number): number return 1 / math.sqrt(x) end

-- ── Vector3 scalar helpers ──────────────────────────────────────────────
-- 0-indexed access. Roblox's Vector3 does not support v[0]; we adapt.
function Math.vget(v: Vector3, i: number): number
	if i == 0 then return v.X elseif i == 1 then return v.Y else return v.Z end
end

function Math.vset(v: Vector3, i: number, x: number): Vector3
	if i == 0 then return Vector3.new(x, v.Y, v.Z)
	elseif i == 1 then return Vector3.new(v.X, x, v.Z)
	else return Vector3.new(v.X, v.Y, x) end
end

function Math.taxiCabMagnitude(v: Vector3): number
	return math.abs(v.X) + math.abs(v.Y) + math.abs(v.Z)
end

function Math.longestVector3Component(v: Vector3): number
	return math.max(math.abs(v.X), math.max(math.abs(v.Y), math.abs(v.Z)))
end

function Math.maxAxisLength(v: Vector3): number
	return Math.longestVector3Component(v)
end

function Math.vector3Abs(v: Vector3): Vector3
	return Vector3.new(math.abs(v.X), math.abs(v.Y), math.abs(v.Z))
end

function Math.lessThan(a: Vector3, b: Vector3): boolean
	return a.X < b.X and a.Y < b.Y and a.Z < b.Z
end

-- Math::planarSize — direct-comparison form (NOT sorted).
function Math.planarSize(size: Vector3): number
	if size.X < size.Y then
		if size.X < size.Z then return size.Y * size.Z
		else return size.Y * size.X end
	else
		if size.Y < size.Z then return size.X * size.Z
		else return size.X * size.Y end
	end
end

-- Math::sortVector3 — ascending x <= y <= z.
function Math.sortVector3(v: Vector3): Vector3
	local x, y, z = v.X, v.Y, v.Z
	if z < y then y, z = z, y end
	if y < x then x, y = y, x end
	if z < y then y, z = z, y end
	return Vector3.new(x, y, z)
end

-- ── Grid snapping ───────────────────────────────────────────────────────
function Math.toGridVector(v: Vector3, grid: Vector3): Vector3
	local units = v / grid  -- component-wise in C++; see note below
	return Vector3.new(
		grid.X * Math.iRound(units.X),
		grid.Y * Math.iRound(units.Y),
		grid.Z * Math.iRound(units.Z)
	)
end

function Math.toGridScalar(v: Vector3, grid: number): Vector3
	return Math.toGridVector(v, Vector3.new(grid, grid, grid))
end

-- Math::snapToAxes — snap a rotation to the closest axis-aligned rotation.
-- Ported from the intent of Math::snapToAxes, which is equivalent to
-- Math::alignAxesClosest applied to the identity matrix (and is what the
-- C++ actually ends up doing for the axis-aligned inputs that
-- Joint::Joint (via snapToGrid) receives).
-- Math::snapToAxes — snap a rotation to the closest axis-aligned rotation.
-- Ported from the intent of Math::snapToAxes, which is equivalent to
-- Math::alignAxesClosest applied to the identity matrix (and is what the
-- C++ actually ends up doing for the axis-aligned inputs that
-- Joint::Joint (via snapToGrid) receives).
function Math.snapToAxes(align: CFrame): CFrame
	-- The three canonical basis vectors we snap to.
	local I = {
		Vector3.new(1, 0, 0),
		Vector3.new(0, 1, 0),
		Vector3.new(0, 0, 1),
	}

	-- Extract the three source axes of `align` (columns of its rotation).
	local sourceAxes = {
		align.RightVector,
		align.UpVector,
		-align.LookVector,
	}

	-- For each source axis, find the closest canonical axis.
	-- bestJ[i] = which canonical axis column i snaps to (1..3)
	-- bestSign[i] = +1 or -1 (whether it points along or opposite)
	-- bestVal[i] = |dot| for tiebreak
	local bestJ = { 0, 0, 0 }
	local bestSign = { 1, 1, 1 }
	local bestVal = { 0, 0, 0 }

	for i = 1, 3 do
		local ax = sourceAxes[i]
		local bestDot, bestK = -1, 0
		for j = 1, 3 do
			local d = I[j]:Dot(ax)
			if math.abs(d) > bestDot then
				bestDot = math.abs(d)
				bestK = j
			end
		end
		bestJ[i] = bestK
		bestSign[i] = (I[bestK]:Dot(ax) >= 0) and 1 or -1
		bestVal[i] = bestDot
	end

	-- The greedy assignment may have collisions (two source axes
	-- grabbing the same canonical axis). Fix by picking the pair with
	-- the highest confidence, then assigning the rest to the remaining
	-- canonical axes.
	local usedCanon = { false, false, false }
	local result = { nil, nil, nil }

	-- Greedy: assign source axes in decreasing order of |dot| so the
	-- most-aligned axis wins its slot.
	for _ = 1, 3 do
		local pick, pickScore = 0, -1
		for i = 1, 3 do
			if result[i] == nil and bestVal[i] > pickScore then
				pick, pickScore = i, bestVal[i]
			end
		end
		if pick == 0 then break end

		-- Prefer the source's first choice; if it's taken, find the
		-- closest unused canonical axis.
		local wantJ = bestJ[pick]
		local chosenJ = nil
		if not usedCanon[wantJ] then
			chosenJ = wantJ
		else
			-- pick any remaining canonical axis with highest |dot|
			local bestAltDot, bestAltJ = -1, nil
			for j = 1, 3 do
				if not usedCanon[j] then
					local d = math.abs(I[j]:Dot(sourceAxes[pick]))
					if d > bestAltDot then
						bestAltDot, bestAltJ = d, j
					end
				end
			end
			chosenJ = bestAltJ
		end

		if chosenJ == nil then
			-- Should not happen (3 sources, 3 canonicals), but guard.
			break
		end

		usedCanon[chosenJ] = true
		local sign = (I[chosenJ]:Dot(sourceAxes[pick]) >= 0) and 1 or -1
		result[pick] = I[chosenJ] * sign
	end

	-- Fallback: fill any nil slot with the identity column to avoid the
	-- original crash (this only triggers if the greedy loop somehow
	-- failed to assign all three, which the algorithm above prevents).
	for i = 1, 3 do
		if result[i] == nil then
			result[i] = I[i]
		end
	end

	-- Build the CFrame from column vectors.
	-- CFrame.new(x, y, z, R00, R01, R02, R10, R11, R12, R20, R21, R22)
	-- Columns: right = result[1], up = result[2], -look = result[3]
	return CFrame.new(0, 0, 0,
		result[1].X, result[2].X, result[3].X,
		result[1].Y, result[2].Y, result[3].Y,
		result[1].Z, result[2].Z, result[3].Z)
end

function Math.snapToGridCF(cf: CFrame, grid: Vector3): CFrame
	local snappedRot = Math.snapToAxes(cf)
	local snappedPos = Math.toGridVector(cf.Position, grid)
	return CFrame.new(snappedPos) * snappedRot
end

function Math.snapToGridCFScalar(cf: CFrame, grid: number): CFrame
	return Math.snapToGridCF(cf, Vector3.new(grid, grid, grid))
end

-- ── Angles / fuzzy comparisons ──────────────────────────────────────────
function Math.angle(v0: Vector3, v1: Vector3): number
	-- Math::angle uses f = v0·v1 (NOT normalized first!)
	local f = v0.X*v1.X + v0.Y*v1.Y + v0.Z*v1.Z
	if f >= 1 then return 0 end
	if f <= -1 then return Math.PI end
	return math.acos(f)
end

function Math.fuzzyEqScalar(f0: number, f1: number, epsilon: number): boolean
	local num1 = math.abs(f0) + 1
	local num2 = math.abs(f0 - f1)
	return f0 == f1 or num2 <= num1 * epsilon
end

function Math.fuzzyEqVec3(v0: Vector3, v1: Vector3, epsilon: number): boolean
	for i = 0, 2 do
		if not Math.fuzzyEqScalar(Math.vget(v0, i), Math.vget(v1, i), epsilon) then
			return false
		end
	end
	return true
end

function Math.fuzzyEqCF(c0: CFrame, c1: CFrame, epsT: number, epsR: number): boolean
	-- translation check
	if not Math.fuzzyEqVec3(c0.Position, c1.Position, epsT) then return false end
	-- rotation check: compare rotation matrix elements
	local _, _, _, a00, a01, a02, a10, a11, a12, a20, a21, a22 = c0:GetComponents()
	local _, _, _, b00, b01, b02, b10, b11, b12, b20, b21, b22 = c1:GetComponents()
	local A = {a00,a01,a02,a10,a11,a12,a20,a21,a22}
	local B = {b00,b01,b02,b10,b11,b12,b20,b21,b22}
	for i = 1, 9 do
		if not Math.fuzzyEqScalar(A[i], B[i], epsR) then return false end
	end
	return true
end

-- Math::fuzzyAxisAligned — exact port of the C++ loop (preserve the `count>=3` placement).
function Math.fuzzyAxisAligned(m0: CFrame, m1: CFrame, radTolerance: number): boolean
	local m0cols = { m0.RightVector, m0.UpVector, -m0.LookVector }
	local m1cols = { m1.RightVector, m1.UpVector, -m1.LookVector }

	for i = 1, 3 do
		local m0col = m0cols[i]
		local matched = false
		for j = 1, 3 do
			if m0col:Cross(m1cols[j]).Magnitude < radTolerance then
				matched = true
				break
			end
		end
		if not matched then return false end
	end
	return true
end

-- ── Normal id / world normal ────────────────────────────────────────────
function Math.getWorldNormal(id: number, coord: CFrame): Vector3
	local sign = 1 - math.floor(id / 3) * 2
	local axis = id % 3
	local col
	if axis == 0 then col = coord.RightVector
	elseif axis == 1 then col = coord.UpVector
	else col = -coord.LookVector end
	return col * sign
end

function Math.getWorldNormalMatrix(id: number, m): Vector3
	local sign = 1 - math.floor(id / 3) * 2
	return m:getColumn(id % 3) * sign
end

-- Math.lua
function Math.getIWorldAtPoint(pos, point, iWorldAtCofm, mass)
	-- Parallel axis theorem: I_point = I_cofm + m * (d² * I₃ - d ⊗ d)
	local d = point - pos
	local dSq = d:Dot(d)
	local I3 = Matrix3.identity()
	return Matrix3.add(iWorldAtCofm, Matrix3.scale(
		Matrix3.sub(Matrix3.scale(I3, dSq), Matrix3.fromRows(
			Vector3.new(d.X*d.X, d.X*d.Y, d.X*d.Z),
			Vector3.new(d.Y*d.X, d.Y*d.Y, d.Y*d.Z),
			Vector3.new(d.Z*d.X, d.Z*d.Y, d.Z*d.Z)
			)), mass))
end

function Math.getClosestObjectNormalId(worldV: Vector3, objectR: CFrame): number
	-- worldObjMul = worldV (row-vector) * objectR  ==  objectR^T * worldV
	local localV = objectR:VectorToObjectSpace(worldV)
	local absX, absY, absZ = math.abs(localV.X), math.abs(localV.Y), math.abs(localV.Z)
	if absX > absY then
		if absX > absZ then return localV.X > 0 and NormalId.NORM_X or NormalId.NORM_X_NEG
		else return localV.Z > 0 and NormalId.NORM_Z or NormalId.NORM_Z_NEG end
	elseif absY > absZ then
		return localV.Y > 0 and NormalId.NORM_Y or NormalId.NORM_Y_NEG
	end
	return localV.Z > 0 and NormalId.NORM_Z or NormalId.NORM_Z_NEG
end

function Math.vectorToObjectSpace(v: Vector3, m: CFrame): Vector3
	return m:VectorToObjectSpace(v)
end

return Math