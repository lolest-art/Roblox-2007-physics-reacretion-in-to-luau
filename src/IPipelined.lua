-- IPipelined.lua
-- Port of v8world/IPipelined.h + IPipelined.cpp
-- Provides pipeline stage tracking for objects (Edge, Primitive, Assembly).
-- An object sits at exactly one stage at a time; walking upstream/downstream
-- from the current stage is how we find the kernel.

local IPipelined = {}
IPipelined.__index = IPipelined

function IPipelined.new()
	return setmetatable({
		currentStage = nil,
	}, IPipelined)
end

function IPipelined:getCurrentStage() return self.currentStage end
function IPipelined:inPipeline() return self.currentStage ~= nil end
function IPipelined:inStage(stage) return self.currentStage == stage end

function IPipelined:putInPipeline(stage)
	assert(stage, "putInPipeline: nil stage")
	assert(not self.currentStage, "putInPipeline: already in pipeline")
	self.currentStage = stage
end

function IPipelined:removeFromPipeline(stage)
	assert(stage, "removeFromPipeline: nil stage")
	assert(self.currentStage == stage, "removeFromPipeline: wrong stage")
	self.currentStage = nil
end

function IPipelined:putInStage(stage)
	assert(stage, "putInStage: nil stage")
	assert(self.currentStage, "putInStage: not in pipeline")
	assert(stage:getUpstream() == self.currentStage, "putInStage: not adjacent upstream")
	assert(self.currentStage:getDownstream() == stage, "putInStage: not adjacent downstream")
	self.currentStage = stage
end

function IPipelined:removeFromStage(stage)
	assert(self.currentStage, "removeFromStage: not in pipeline")
	assert(stage, "removeFromStage: nil stage")
	assert(stage == self.currentStage, "removeFromStage: wrong stage")
	assert(stage:getUpstream(), "removeFromStage: no upstream")
	self.currentStage = stage:getUpstream()
end

-- Stage type constants (must match IStage order)
IPipelined.StageType = {
	KERNEL_STAGE    = 0,
	SIMJOB_STAGE    = 1,
	SEPARATE_STAGE  = 2,
	SLEEP_STAGE     = 3,
	COLLISION_STAGE = 4,
	ASSEMBLY_STAGE  = 5,
	CLUMP_STAGE     = 6,
	JOINT_STAGE     = 7,
}

-- Walk the stage chain comparing stage type numbers to find the target.
-- Mirrors IPipelined::getStage exactly.
function IPipelined:getStage(stageType)
	assert(self.currentStage, "getStage: not in pipeline")
	local stage = self.currentStage
	local target = type(stageType) == "number" and stageType or stageType
	while stage and stage:getStageType() ~= target do
		if stage:getStageType() > target then
			stage = stage:getUpstream()
		else
			stage = stage:getDownstream()
		end
	end
	assert(stage, "getStage: failed to find stage")
	return stage
end

-- Kernel is the KERNEL_STAGE stage object.
function IPipelined:inKernel()
	if not self.currentStage then return false end
	local ok, stage = pcall(function() return self:getStage(IPipelined.StageType.KERNEL_STAGE) end)
	return ok and stage ~= nil
end

function IPipelined:getKernel()
	assert(self:inKernel(), "getKernel: not in kernel")
	return self:getStage(IPipelined.StageType.KERNEL_STAGE)
end

function IPipelined:putInKernel(kernel)
	self:putInStage(kernel)
end

function IPipelined:removeFromKernel()
	assert(self.currentStage, "removeFromKernel: not in pipeline")
	assert(self.currentStage:getStageType() == IPipelined.StageType.KERNEL_STAGE,
		"removeFromKernel: not in kernel stage")
	self:removeFromStage(self.currentStage)
end

return IPipelined