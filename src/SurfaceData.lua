
-- SurfaceData.lua
-- Port of v8world/SurfaceData.h.
-- Defaults: paramA = -0.5, paramB = 0.5, inputType = NO_INPUT.

local Controller = require(script.Parent.Controller)

local SurfaceData = {}
SurfaceData.__index = SurfaceData

function SurfaceData.new(inputType: number?, paramA: number?, paramB: number?)
	return setmetatable({
		inputType = inputType or Controller.InputType.NO_INPUT,
		paramA    = paramA    or -0.5,
		paramB    = paramB    or  0.5,
	}, SurfaceData)
end

function SurfaceData:equals(other): boolean
	return self.inputType == other.inputType
		and self.paramA == other.paramA
		and self.paramB == other.paramB
end

function SurfaceData:isEmpty(): boolean
	local e = SurfaceData.empty()
	return self.inputType == e.inputType
		and self.paramA == e.paramA
		and self.paramB == e.paramB
end

-- Returns the shared "empty" SurfaceData singleton.
local emptySingleton = SurfaceData.new()
function SurfaceData.empty(): any
	return emptySingleton
end

return SurfaceData