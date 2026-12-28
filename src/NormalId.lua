--!strict
-- NormalId.lua
-- Port of util/NormalId.h + util/NormalId.cpp
-- Enum values MUST match SurfaceType.h usage downstream.

local NormalId = {
	NORM_X       = 0,
	NORM_Y       = 1,
	NORM_Z       = 2,
	NORM_X_NEG   = 3,
	NORM_Y_NEG   = 4,
	NORM_Z_NEG   = 5,
	NORM_UNDEFINED = 6,
}

function NormalId.intToNormalId(n: number): number
	return n
end

function NormalId.validNormalId(id: number): boolean
	return id >= NormalId.NORM_X and id <= NormalId.NORM_Z_NEG
end

function NormalId.normalIdOpposite(id: number): number
	return (id + NormalId.NORM_X_NEG) % NormalId.NORM_UNDEFINED
end

function NormalId.normalIdToVector3(id: number): Vector3
	if id == NormalId.NORM_X then return Vector3.new(1, 0, 0)
	elseif id == NormalId.NORM_Y then return Vector3.new(0, 1, 0)
	elseif id == NormalId.NORM_Z then return Vector3.new(0, 0, 1)
	elseif id == NormalId.NORM_X_NEG then return Vector3.new(-1, 0, 0)
	elseif id == NormalId.NORM_Y_NEG then return Vector3.new(0, -1, 0)
	elseif id == NormalId.NORM_Z_NEG then return Vector3.new(0, 0, -1)
	end
	return Vector3.zero
end

function NormalId.Vector3ToNormalId(v: Vector3): number
	if v.X == 1 then return NormalId.NORM_X end
	if v.Y == 1 then return NormalId.NORM_Y end
	if v.Z == 1 then return NormalId.NORM_Z end
	if v.X == -1 then return NormalId.NORM_X_NEG end
	if v.Y == -1 then return NormalId.NORM_Y_NEG end
	if v.Z == -1 then return NormalId.NORM_Z_NEG end
	return NormalId.NORM_UNDEFINED
end

function NormalId.Matrix3ToNormalId(m: CFrame): number
	return NormalId.Vector3ToNormalId(-m.LookVector)  -- getColumn(2) is -LookVector
end

function NormalId.normalIdToU(id: number): number
	if id == NormalId.NORM_X then return NormalId.NORM_Z_NEG
	elseif id == NormalId.NORM_Y then return NormalId.NORM_X_NEG
	elseif id == NormalId.NORM_Z then return NormalId.NORM_X
	elseif id == NormalId.NORM_X_NEG then return NormalId.NORM_Z
	elseif id == NormalId.NORM_Y_NEG then return NormalId.NORM_X
	elseif id == NormalId.NORM_Z_NEG then return NormalId.NORM_X_NEG
	end
	return NormalId.NORM_Y
end

function NormalId.normalIdToV(id: number): number
	if id == NormalId.NORM_X then return NormalId.NORM_Y
	elseif id == NormalId.NORM_Y then return NormalId.NORM_Z
	elseif id == NormalId.NORM_Z then return NormalId.NORM_Y
	elseif id == NormalId.NORM_X_NEG then return NormalId.NORM_Y
	elseif id == NormalId.NORM_Y_NEG then return NormalId.NORM_Z
	elseif id == NormalId.NORM_Z_NEG then return NormalId.NORM_Y
	end
	return NormalId.NORM_Y
end

function NormalId.normalIdToMatrix3(id: number): CFrame
	-- Returns the face-aligned CFrame whose column 2 (positive Z) equals
	-- the face normal. For identity face NORM_Z, this is identity.
	-- Built from normalIdToU/V per normalIdToMatrix3Internal.
	local u = NormalId.normalIdToVector3(NormalId.normalIdToU(id))
	local v = NormalId.normalIdToVector3(NormalId.normalIdToV(id))
	local n = NormalId.normalIdToVector3(id)
	-- CFrame(row0=u, row1=v, row2=n)  -> columns (u.X, v.X, n.X), etc.
	return CFrame.new(0, 0, 0,
		u.X, v.X, n.X,
		u.Y, v.Y, n.Y,
		u.Z, v.Z, n.Z)
end

function NormalId.uvwToObject(uvw: Vector3, faceId: number): Vector3
	if faceId == NormalId.NORM_X then
		return Vector3.new(uvw.Z, uvw.Y, -uvw.X)
	elseif faceId == NormalId.NORM_Y then
		return Vector3.new(-uvw.X, uvw.Z, uvw.Y)
	elseif faceId == NormalId.NORM_Z then
		return Vector3.new(uvw.X, uvw.Y, uvw.Z)
	elseif faceId == NormalId.NORM_X_NEG then
		return Vector3.new(-uvw.Z, uvw.Y, uvw.X)
	elseif faceId == NormalId.NORM_Y_NEG then
		return Vector3.new(uvw.X, -uvw.Z, uvw.Y)
	elseif faceId == NormalId.NORM_Z_NEG then
		return Vector3.new(-uvw.X, uvw.Y, -uvw.Z)
	end
	return Vector3.new(1, 0, 0)
end

function NormalId.objectToUvw(obj: Vector3, faceId: number): Vector3
	if faceId == NormalId.NORM_X then
		return Vector3.new(-obj.Z, obj.Y, obj.X)
	elseif faceId == NormalId.NORM_Y then
		return Vector3.new(-obj.X, obj.Z, obj.Y)
	elseif faceId == NormalId.NORM_Z then
		return Vector3.new(obj.X, obj.Y, obj.Z)
	elseif faceId == NormalId.NORM_X_NEG then
		return Vector3.new(obj.Z, obj.Y, -obj.X)
	elseif faceId == NormalId.NORM_Y_NEG then
		return Vector3.new(obj.X, obj.Z, -obj.Y)
	elseif faceId == NormalId.NORM_Z_NEG then
		return Vector3.new(-obj.X, obj.Y, -obj.Z)
	end
	return Vector3.new(1, 0, 0)
end

return NormalId