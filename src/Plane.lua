
-- Plane.lua
-- Replaces G3D::Plane. Matches G3D 6.09:
--   * 3-point ctor uses normal = (v1-v0).cross(v2-v0).direction()
--   * halfSpaceContains(p) == normal:dot(p) + distance >= 0

local Plane = {}
Plane.__index = Plane

function Plane.newFromNormalPoint(normal: Vector3, point: Vector3)
	return setmetatable({
		_normal = normal,
		_distance = -normal:Dot(point),
	}, Plane)
end

function Plane.newFromPoints(v0: Vector3, v1: Vector3, v2: Vector3)
	local n = (v1 - v0):Cross(v2 - v0).Unit
	return setmetatable({
		_normal = n,
		_distance = -n:Dot(v0),
	}, Plane)
end

function Plane:normal(): Vector3
	return self._normal
end

function Plane:distance(): number
	return self._distance
end

function Plane:getEquation(): (Vector3, number)
	return self._normal, self._distance
end

function Plane:halfSpaceContains(p: Vector3): boolean
	return self._normal:Dot(p) + self._distance >= 0
end

return Plane