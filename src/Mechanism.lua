-- Mechanism.lua
-- Port of v8world/Mechanism.h + Mechanism.cpp
-- A Mechanism is a group of assemblies connected by non-rigid joints
-- (hinges, glue). It tracks which assemblies move together as a whole.

local Mechanism = {}
Mechanism.__index = Mechanism

function Mechanism.new()
	return setmetatable({
		assemblies = {},
		trackers = {},
	}, Mechanism)
end

function Mechanism:getAssemblies() return self.assemblies end

function Mechanism:insertAssembly(a)
	self.assemblies[a] = true
	a:setMechanism(self)
end

function Mechanism:removeAssembly(a)
	self.assemblies[a] = nil
	a:setMechanism(nil)
end

function Mechanism:absorb(smaller)
	-- Move all assemblies from `smaller` into `self`
	local list = {}
	for a in pairs(smaller.assemblies) do
		table.insert(list, a)
	end
	for _, a in ipairs(list) do
		smaller:removeAssembly(a)
		self:insertAssembly(a)
	end
	-- Transfer trackers
	for _, t in ipairs(smaller.trackers) do
		t:setMechanism(self)
	end
	smaller.trackers = {}
end

function Mechanism:notifyMovingPrimitives()
	for a in pairs(self.assemblies) do
		a:notifyMoved()
	end
end

function Mechanism.getMechanismFromPrimitive(primitive)
	if primitive and primitive:getAssembly() then
		return primitive:getAssembly():getMechanism()
	end
	return nil
end

-- ── MechanismTracker ──────────────────────────────────────────────────
local MechanismTracker = {}
MechanismTracker.__index = MechanismTracker

function MechanismTracker.new()
	return setmetatable({ mechanism = nil }, MechanismTracker)
end

function MechanismTracker:tracking()
	return self.mechanism ~= nil
end

function MechanismTracker:stopTracking()
	if self.mechanism then
		for i, t in ipairs(self.mechanism.trackers) do
			if t == self then
				table.remove(self.mechanism.trackers, i)
				break
			end
		end
		self.mechanism = nil
	end
end

function MechanismTracker:getMechanism()
	return self.mechanism
end

function MechanismTracker:setMechanism(m)
	self:stopTracking()
	if m then
		table.insert(m.trackers, self)
		self.mechanism = m
	end
end

function MechanismTracker.transferTrackers(from, to)
	while #from.trackers > 0 do
		from.trackers[#from.trackers]:setMechanism(to)
	end
end

Mechanism.MechanismTracker = MechanismTracker

return Mechanism