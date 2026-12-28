-- KernelInput.lua
-- Port of v8kernel/KernelInput.h
-- Goal-tracking input for RotateConnector. RotateVJoint (stepper) and
-- RotatePJoint (motor) push values into this each UI step. The connector
-- reads currentGoal each kernel substep to compute the driving torque.

local Constants = require(script.Parent.Constants)

local KernelInput = {}
KernelInput.__index = KernelInput

function KernelInput.new()
	return setmetatable({
		lastGoal = 0,
		currentGoal = 0,
		increment = 0,
		latchToZero = false,
	}, KernelInput)
end

function KernelInput:_steps(): number
	return Constants.kernelStepsPerUiStep()
end

-- Called by RotateConnector each kernel substep to declare the target.
-- If the increment previously latched to zero (motor stopped), smooths
-- the restart by averaging toward the new goal.
function KernelInput:setGoal(goal: number)
	if self.latchToZero then
		self.latchToZero = false
		self.currentGoal = (self.currentGoal + goal) * 0.5
	end
	self.currentGoal = self.currentGoal + self.increment
end

-- Called by RotateVJoint (stepper) with the per-substep delta.
function KernelInput:setDelta(value: number)
	self.increment = value
	if value == 0 then
		self.latchToZero = true
	end
end

-- Called by RotatePJoint (motor) with the target value + an increment
-- calculation function. If the target didn't change, snaps to it and
-- zeroes the increment; otherwise runs the calculator.
function KernelInput:setGoalCalc(value: number, calculateIncrementFunc)
	if value == self.lastGoal then
		self.currentGoal = value
		self.increment = 0
	else
		self.lastGoal = value
		self.increment = calculateIncrementFunc(value, self.currentGoal, self:_steps())
	end
end

-- Read current state. C++'s get() takes (lastGoal, currentGoal, increment)
-- but the first param is pass-by-value (decompiler artifact) — the value
-- is never written back. So we just return the tuple and let callers
-- discard lastGoal if they want to match C++ semantics.
function KernelInput:get()
	return self.lastGoal, self.currentGoal, self.increment
end

return KernelInput