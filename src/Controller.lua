--!strict
-- Controller.lua
-- Port of v8world/Controller.h (only the subset used by RotateJoint).
-- SurfaceData holds a Controller::InputType enum value.

local Controller = {}
Controller.__index = Controller

-- InputType enum — MUST match Controller.h numeric order.
Controller.InputType = {
	NO_INPUT            = 0,
	LEFT_TRACK_INPUT    = 1,
	RIGHT_TRACK_INPUT   = 2,
	RIGHT_LEFT_INPUT    = 3,
	BACK_FORWARD_INPUT  = 4,
	STRAFE_INPUT        = 5,   -- present in header, absent from Controller.cpp enum desc
	UP_DOWN_INPUT       = 6,
	BUTTON_1_INPUT      = 7,
	BUTTON_2_INPUT      = 8,
	BUTTON_3_INPUT      = 9,
	BUTTON_4_INPUT      = 10,
	BUTTON_3_4_INPUT    = 11,
	CONSTANT_INPUT      = 12,
	SIN_INPUT           = 13,
	NUM_INPUT_TYPES     = 14,
}

Controller.ControllerType = {
	NO_CONTROLLER        = 0,
	PRIMARY_CONTROLLER   = 1,
	SECONDARY_CONTROLLER = 2,
	PAD_ONE_CONTROLLER   = 3,
	PAD_TWO_CONTROLLER   = 4,
	AI_CHASE_CONTROLLER  = 5,
	AI_FLEE_CONTROLLER   = 6,
	PLAYER_CONTROLLER    = 7,
	NUM_CONTROLLER_TYPES = 8,
}

-- Base getValue returns 0, matching Controller.h's default.
function Controller:getValue(inputType: number): number
	return 0.0
end

-- Placeholder static null controller (matches NullController::getStaticNullController).
local NullController = setmetatable({}, { __index = Controller })
function NullController.getStaticNullController()
	return NullController
end
function NullController:getControllerType() return Controller.ControllerType.NO_CONTROLLER end
function NullController:hasIntelligence() return false end
function NullController:isUserController() return false end

Controller.NullController = NullController

return Controller