--!strict
-- Constants.lua
-- Port of v8kernel/Constants.h + v8kernel/Constants.cpp

local Math = require(script.Parent.Parent.util.Math)

local Constants = {}

-- Measured joint forces by overlap grid size (index 1..7)
Constants.MAX_LEGO_JOINT_FORCES_MEASURED = { 0, 1.098, 2.1340001, 2.427, 3.191, 4.5710001, 4.6810002 }

-- Time constants
function Constants.uiStepsPerSec()          return 30 end
function Constants.worldStepsPerUiStep()    return 8 end
function Constants.kernelStepsPerWorldStep() return 19 end
function Constants.worldStepsPerSec()       return 240 end
function Constants.kernelStepsPerSec()      return 4560 end
function Constants.kernelStepsPerUiStep()   return 152 end

function Constants.uiDt()     return 1 / 30 end
function Constants.worldDt()  return 1 / 240 end
function Constants.kernelDt() return 1 / 4560 end

-- Gravity
local gravity = Vector3.new(0, -9.8100004, 0)
function Constants.getKmsGravity() return gravity end

function Constants.getElasticMultiplier(elasticity: number): number
	if elasticity < 0.05 then return 0.28 end
	if elasticity < 0.26 then return 0.42 end
	if elasticity < 0.51 then return 0.57 end
	if elasticity < 0.76 then return 0.80 end
	return 1.0
end

-- Port of Constants::getKmsMaxJointForce
function Constants.getKmsMaxJointForce(grid1: number, grid2: number): number
	-- Both grid sizes are assumed to be on the 0.1 grid (i.e. multiples of 0.1).
	-- iRound to integer grid units.
	local grid1int = math.max(1, Math.iRound(grid1))
	local grid2int = math.max(1, Math.iRound(grid2))

	local overlap = math.max(grid1int, grid2int)
	local width   = math.min(grid1int, grid2int)

	local maxJointForce
	if overlap < 7 then
		maxJointForce = Constants.MAX_LEGO_JOINT_FORCES_MEASURED[overlap]
	else
		maxJointForce = Constants.MAX_LEGO_JOINT_FORCES_MEASURED[7] * (overlap * 0.14285715 * 4.6810002)
	end

	maxJointForce = maxJointForce * 0.5
	maxJointForce = maxJointForce * width
	return maxJointForce * 7500.0
end

-- Helper: clip a size vector to a minimum of 1 in each axis
local function getClippedSortedSize(v: Vector3): Vector3
	return Vector3.new(
		math.max(v.X, 1),
		math.max(v.Y, 1),
		math.max(v.Z, 1)
	)
end

-- Port of Constants::getJointKMultiplier (a big switch)
local function getJointKMultiplier(s: Vector3, ball: boolean): number
	local x = math.floor(s.X)
	local y = math.floor(s.Y)
	local z = math.floor(s.Z)

	if ball then
		if x == 1 then return 0.23 end
		if x == 2 then return 1.49 end
		if x == 3 then return 4.43 end
		if x == 4 then return 11.5 end
		return (x * x * x) * 0.175
	end

	if x == 1 then
		if y == 1 then
			if z == 1 then return 0.91 end
			if z == 2 then return 1.61 end
			if z == 3 then return 2.00 end
			if z == 4 then return 2.13 end
			if z < 15 then return z * 0.4 end
			return z * 0.4
		end
		if y == 2 then
			if z == 2 then return 3.50 end
			if z == 3 then return 4.16 end
			if z == 4 then return 4.79 end
			if z < 15 then return z * 0.9 end
			return z * 0.75
		end
		if y == 3 then
			if z < 7 then return z * 1.66 end
			return z * 1.18
		end
		if y == 4 then
			if z < 7 then return z * 2.26 end
			return z * 1.53
		end
		return (y * 0.3 + 0.66) * z
	end
	if x == 2 then
		if y == 2 then
			if z == 2 then return 7.34 end
			if z == 3 then return 9.90 end
			if z == 4 then return 11.22 end
			if z < 15 then return z * 1.9 end
			return z * 1.5
		end
		if y == 3 then
			if z == 3 then return 15.0 end
			if z == 4 then return 19.0 end
			if z < 15 then return z * 2.0 end
			return z * 1.5
		end
		return (y * 0.66) * z
	end
	return (x * y * z) * 0.25
end

-- Port of Constants::getJointK
function Constants.getJointK(gridSize: Vector3, ball: boolean): number
	local sorted = Math.sortVector3(gridSize)
	local clipped = getClippedSortedSize(sorted)
	local multiplier = getJointKMultiplier(clipped, ball)
	if sorted.X < 1.0 then
		multiplier = multiplier * sorted.X
	end
	return multiplier * 960000.0
end

return Constants