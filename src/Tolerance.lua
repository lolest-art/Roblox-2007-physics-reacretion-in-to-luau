--!strict
-- Tolerance.lua
-- Port of util/Tolerance.h (only the inline partsUnaligned matters here).

local Tolerance = {}

-- (p1 - p0).squaredMagnitude() > 0.0025000001
function Tolerance.pointsUnaligned(p0: Vector3, p1: Vector3): boolean
	return (p1 - p0).Magnitude^2 > 0.0025000001
end

return Tolerance