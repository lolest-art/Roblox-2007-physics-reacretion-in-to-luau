
-- CollisionDetection.lua
-- The subset of G3D::CollisionDetection used by RBX physics.
-- Signatures match G3D 6.09.

local CollisionDetection = {}

-- 5-arg AABB slab test. Sets `inside = true` if origin is inside the box.
function CollisionDetection.collisionLocationForMovingPointFixedAABox(
	origin: Vector3, direction: Vector3, box, location: Vector3, inside: boolean)
	local tmin = -math.huge
	local tmax = math.huge
	local isInside = true

	local axes = { "X", "Y", "Z" }
	for _, ax in ipairs(axes) do
		local o = origin[ax]
		local d = direction[ax]
		local lo = box.low[ax]
		local hi = box.high[ax]

		if math.abs(d) < 1e-12 then
			if o < lo or o > hi then return false, location, false end
		else
			local inv = 1 / d
			local t1 = (lo - o) * inv
			local t2 = (hi - o) * inv
			if t1 > t2 then t1, t2 = t2, t1 end
			if t1 > tmin then tmin = t1 end
			if t2 < tmax then tmax = t2 end
			if tmin > tmax then return false, location, false end
		end

		if o < lo or o > hi then isInside = false end
	end

	local t
	if tmin >= 0 then t = tmin
	elseif tmax >= 0 then t = tmax
	else return false, location, isInside end

	location = origin + direction * t
	return true, location, isInside
end

-- Ray vs sphere. Returns (hit:boolean, worldHitPoint:Vector3, t:number).
-- Returns hit=false, t=math.huge on miss.
function CollisionDetection.collisionTimeForMovingPointFixedSphere(
	origin: Vector3, direction: Vector3, sphere)
	local oc = origin - sphere.center
	local a = direction:Dot(direction)
	if a <= 0 then return false, Vector3.zero, math.huge end

	local b = 2 * oc:Dot(direction)
	local c = oc:Dot(oc) - sphere.radius * sphere.radius
	local disc = b*b - 4*a*c
	if disc < 0 then return false, Vector3.zero, math.huge end

	local sq = math.sqrt(disc)
	local t = (-b - sq) / (2*a)
	if t < 0 then t = (-b + sq) / (2*a) end
	if t < 0 then return false, Vector3.zero, math.huge end

	return true, origin + direction * t, t
end

return CollisionDetection