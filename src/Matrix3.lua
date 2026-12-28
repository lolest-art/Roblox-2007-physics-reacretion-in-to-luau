type Matrix3Impl = {
	c0: Vector3,
	c1: Vector3,
	c2: Vector3,
}

local Matrix3 = {}
Matrix3.__index = Matrix3

function Matrix3.new(c0: Vector3, c1: Vector3, c2: Vector3): Matrix3Impl
	return setmetatable({ c0 = c0, c1 = c1, c2 = c2 }, Matrix3)
end

function Matrix3.identity(): Matrix3Impl
	return Matrix3.new(Vector3.new(1,0,0), Vector3.new(0,1,0), Vector3.new(0,0,1))
end

function Matrix3.zero(): Matrix3Impl
	return Matrix3.new(Vector3.zero, Vector3.zero, Vector3.zero)
end

function Matrix3.fromDiagonal(v: Vector3): Matrix3Impl
	return Matrix3.new(
		Vector3.new(v.X, 0, 0),
		Vector3.new(0, v.Y, 0),
		Vector3.new(0, 0, v.Z)
	)
end

function Matrix3.fromRows(r0: Vector3, r1: Vector3, r2: Vector3): Matrix3Impl
	return Matrix3.new(
		Vector3.new(r0.X, r1.X, r2.X),
		Vector3.new(r0.Y, r1.Y, r2.Y),
		Vector3.new(r0.Z, r1.Z, r2.Z)
	)
end

function Matrix3.fromCFrame(cf: CFrame): Matrix3Impl
	local _, _, _, R00, R01, R02, R10, R11, R12, R20, R21, R22 = cf:GetComponents()
	return Matrix3.new(
		Vector3.new(R00, R10, R20),
		Vector3.new(R01, R11, R21),
		Vector3.new(R02, R12, R22)
	)
end

function Matrix3:toCFrame(): CFrame
	return CFrame.new(0, 0, 0,
		self.c0.X, self.c1.X, self.c2.X,
		self.c0.Y, self.c1.Y, self.c2.Y,
		self.c0.Z, self.c1.Z, self.c2.Z)
end

function Matrix3:getColumn(i: number): Vector3
	if i == 0 then return self.c0
	elseif i == 1 then return self.c1
	else return self.c2 end
end

function Matrix3:setColumn(i: number, v: Vector3)
	if i == 0 then self.c0 = v
	elseif i == 1 then self.c1 = v
	else self.c2 = v end
end

function Matrix3:getRow(i: number): Vector3
	if i == 0 then return Vector3.new(self.c0.X, self.c1.X, self.c2.X)
	elseif i == 1 then return Vector3.new(self.c0.Y, self.c1.Y, self.c2.Y)
	else return Vector3.new(self.c0.Z, self.c1.Z, self.c2.Z) end
end

function Matrix3:get(row: number, col: number): number
	local v = self:getColumn(col)
	if row == 0 then return v.X
	elseif row == 1 then return v.Y
	else return v.Z end
end

function Matrix3:mulVec(v: Vector3): Vector3
	return self.c0 * v.X + self.c1 * v.Y + self.c2 * v.Z
end

function Matrix3:mulVecT(v: Vector3): Vector3
	return Vector3.new(self.c0:Dot(v), self.c1:Dot(v), self.c2:Dot(v))
end

function Matrix3.mul(a: Matrix3Impl, b: Matrix3Impl): Matrix3Impl
	return Matrix3.new(
		a:mulVec(b.c0),
		a:mulVec(b.c1),
		a:mulVec(b.c2)
	)
end

function Matrix3.transpose(m: Matrix3Impl): Matrix3Impl
	return Matrix3.new(m:getRow(0), m:getRow(1), m:getRow(2))
end

function Matrix3.add(a: Matrix3Impl, b: Matrix3Impl): Matrix3Impl
	return Matrix3.new(a.c0 + b.c0, a.c1 + b.c1, a.c2 + b.c2)
end

function Matrix3.sub(a: Matrix3Impl, b: Matrix3Impl): Matrix3Impl
	return Matrix3.new(a.c0 - b.c0, a.c1 - b.c1, a.c2 - b.c2)
end

function Matrix3.scale(a: Matrix3Impl, s: number): Matrix3Impl
	return Matrix3.new(a.c0 * s, a.c1 * s, a.c2 * s)
end

function Matrix3.det(m: Matrix3Impl): number
	return m.c0.X * (m.c1.Y * m.c2.Z - m.c1.Z * m.c2.Y)
	- m.c1.X * (m.c0.Y * m.c2.Z - m.c0.Z * m.c2.Y)
		+ m.c2.X * (m.c0.Y * m.c1.Z - m.c0.Z * m.c1.Y)
end

function Matrix3:isOrthonormal(): boolean
	local I = Matrix3.mul(self, Matrix3.transpose(self))
	local tol = 1e-4
	for r = 0, 2 do
		for c = 0, 2 do
			local expected = (r == c) and 1 or 0
			if math.abs(I:get(r, c) - expected) > tol then return false end
		end
	end
	return true
end

function Matrix3:orthonormalize()
	local c0 = self.c0.Unit
	local c1 = (self.c1 - c0 * c0:Dot(self.c1)).Unit
	local c2 = c0:Cross(c1)
	self.c0, self.c1, self.c2 = c0, c1, c2
end

function Matrix3:equals(other: Matrix3Impl): boolean
	return self.c0 == other.c0 and self.c1 == other.c1 and self.c2 == other.c2
end
return Matrix3