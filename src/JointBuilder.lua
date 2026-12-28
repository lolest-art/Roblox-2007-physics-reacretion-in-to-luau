
-- JointBuilder.lua
-- Port of v8world/JointBuilder.h + v8world/JointBuilder.cpp
--
-- Tries Rotate → Weld → Snap → Glue for each of 6 face directions.
-- First match wins.

local RotateJoint = require(script.Parent.RotateJoint)
local WeldJoint   = require(script.Parent.WeldJoint)
local SnapJoint   = require(script.Parent.SnapJoint)
local GlueJoint   = require(script.Parent.GlueJoint)
local Math        = require(script.Parent.Parent.util.Math)

local JointBuilder = {}

function JointBuilder.canJoin(p0, p1)
	local fuzzy0 = p0:getFastFuzzyExtents()
	local fuzzy1 = p1:getFastFuzzyExtents()

	if fuzzy0:separatedByMoreThan(fuzzy1, 0.05) then
		return nil
	end

	local c0 = p0:getCoordinateFrame()
	local c1 = p1:getCoordinateFrame()

	for i = 0, 5 do
		local tempI = i % 3

		-- c0Rotation = c0.rotation's tempI-th column, scaled by +/-1
		local col
		if tempI == 0 then col = c0.RightVector
		elseif tempI == 1 then col = c0.UpVector
		else col = -c0.LookVector end

		local scale = (math.floor(i / 3) * -2 + 1)
		col = col * scale

		local id2 = Math.getClosestObjectNormalId(-col, c1)

		local joint = RotateJoint.RotateJoint.canBuildJoint(p0, p1, i, id2)
		if joint then return joint end

		joint = WeldJoint.canBuildJoint(p0, p1, i, id2)
		if joint then return joint end

		joint = SnapJoint.canBuildJoint(p0, p1, i, id2)
		if joint then return joint end

		joint = GlueJoint.canBuildJoint(p0, p1, i, id2)
		if joint then return joint end
	end

	return nil
end

return JointBuilder