-- Quaternion.lua
-- Replaces G3D::Quaternion (w, x, y, z order, per G3D 6.09).
-- Provides the subset used by RBX::Quaternion (util/Quaternion.cpp)
-- and SimBody's step().

local Quaternion = {}
Quaternion.__index = Quaternion

function Quaternion.new(w: number, x: number, y: number, z: number)
	return setmetatable({ w = w, x = x, y = y, z = z }, Quaternion)
end

function Quaternion.identity()
	return Quaternion.new(1, 0, 0, 0)
end

-- From a 3x3 rotation matrix (Shepperd's method). Matches G3D 6.09.
function Quaternion.fromMatrix3(m)
	local R00, R01, R02 = m:get(0,0), m:get(0,1), m:get(0,2)
	local R10, R11, R12 = m:get(1,0), m:get(1,1), m:get(1,2)
	local R20, R21, R22 = m:get(2,0), m:get(2,1), m:get(2,2)
	local trace = R00 + R11 + R22

	if trace > 0 then
		local s = math.sqrt(trace + 1.0) * 2.0   -- s = 4 * w
		return Quaternion.new(0.25 * s, (R21 - R12) / s, (R02 - R20) / s, (R10 - R01) / s)
	elseif R00 > R11 and R00 > R22 then
		local s = math.sqrt(1.0 + R00 - R11 - R22) * 2.0   -- s = 4 * x
		return Quaternion.new((R21 - R12) / s, 0.25 * s, (R01 + R10) / s, (R02 + R20) / s)
	elseif R11 > R22 then
		local s = math.sqrt(1.0 + R11 - R00 - R22) * 2.0   -- s = 4 * y
		return Quaternion.new((R02 - R20) / s, (R01 + R10) / s, 0.25 * s, (R12 + R21) / s)
	else
		local s = math.sqrt(1.0 + R22 - R00 - R11) * 2.0   -- s = 4 * z
		return Quaternion.new((R10 - R01) / s, (R02 + R20) / s, (R12 + R21) / s, 0.25 * s)
	end
end

-- Axis-angle ctor. Matches G3D 6.09: axis is normalized; angle==0 gives identity.
function Quaternion.fromAxisAngle(axis: Vector3, angle: number)
	local len = axis.Magnitude
	if len < 1e-12 then
		return Quaternion.identity()
	end
	local half = angle * 0.5
	local s = math.sin(half) / len
	return Quaternion.new(math.cos(half), axis.X * s, axis.Y * s, axis.Z * s)
end

-- Axis-angle ctor with UNNORMALIZED axis (used by G3D for pure quaternion at angle 0).
function Quaternion.pure(axis: Vector3)
	return Quaternion.new(0, axis.X, axis.Y, axis.Z)
end

function Quaternion:dot(o): number
	return self.w * o.w + self.x * o.x + self.y * o.y + self.z * o.z
end

function Quaternion:magnitude(): number
	return math.sqrt(self.w*self.w + self.x*self.x + self.y*self.y + self.z*self.z)
end

function Quaternion:normalize()
	local m = self:magnitude()
	if m > 0 then
		local inv = 1 / m
		self.w, self.x, self.y, self.z = self.w*inv, self.x*inv, self.y*inv, self.z*inv
	end
end

-- Operator * — dispatches on operand types:
--   Quaternion * Quaternion → Hamilton product
--   Quaternion * number     → component-wise scale
--   number * Quaternion     → component-wise scale
function Quaternion.__mul(a, b)
	-- Scalar × Quaternion
	if type(a) == "number" and type(b) == "table" then
		return Quaternion.new(a * b.w, a * b.x, a * b.y, a * b.z)
	end
	-- Quaternion × Scalar
	if type(a) == "table" and type(b) == "number" then
		return Quaternion.new(a.w * b, a.x * b, a.y * b, a.z * b)
	end
	-- Quaternion × Quaternion (Hamilton)
	return Quaternion.new(
		a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
		a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
		a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
		a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
	)
end

function Quaternion.__add(a, b)
	return Quaternion.new(a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z)
end

function Quaternion.__sub(a, b)
	return Quaternion.new(a.w - b.w, a.x - b.x, a.y - b.y, a.z - b.z)
end

function Quaternion.__unm(a)
	return Quaternion.new(-a.w, -a.x, -a.y, -a.z)
end

function Quaternion:toMatrix3()
	local xx, yy, zz = self.x*self.x, self.y*self.y, self.z*self.z
	local xy, xz, yz = self.x*self.y, self.x*self.z, self.y*self.z
	local wx, wy, wz = self.w*self.x, self.w*self.y, self.w*self.z
	-- row-major entries
	local R00 = 1 - 2*(yy + zz); local R01 = 2*(xy - wz);     local R02 = 2*(xz + wy)
	local R10 = 2*(xy + wz);     local R11 = 1 - 2*(xx + zz); local R12 = 2*(yz - wx)
	local R20 = 2*(xz - wy);     local R21 = 2*(yz + wx);     local R22 = 1 - 2*(xx + yy)
	return {
		c0 = Vector3.new(R00, R10, R20),
		c1 = Vector3.new(R01, R11, R21),
		c2 = Vector3.new(R02, R12, R22),
	}
end

-- Converts to a CFrame rotation (0-position).
function Quaternion:toCFrame(): CFrame
	return CFrame.new(0, 0, 0,
		-- row 0
		1 - 2*(self.y*self.y + self.z*self.z),
		2*(self.x*self.y - self.w*self.z),
		2*(self.x*self.z + self.w*self.y),
		-- row 1
		2*(self.x*self.y + self.w*self.z),
		1 - 2*(self.x*self.x + self.z*self.z),
		2*(self.y*self.z - self.w*self.x),
		-- row 2
		2*(self.x*self.z - self.w*self.y),
		2*(self.y*self.z + self.w*self.x),
		1 - 2*(self.x*self.x + self.y*self.y)
	)
end

return Quaternion