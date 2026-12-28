-- ContactManager.lua
-- Port of v8world/ContactManager.h + ContactManager.cpp
-- Manages active contact pairs. Steps them each world step (matching
-- the C++ SeparateStage::stepWorld which iterates contacts and calls
-- contact->step(uiStepId)).

local SpatialHash = require(script.Parent.SpatialHash)
local Contact     = require(script.Parent.Contact)
local Primitive   = require(script.Parent.Primitive)

local ContactManager = {}
ContactManager.__index = ContactManager

function ContactManager.new(world)
	return setmetatable({
		world = world,
		spatialHash = SpatialHash.new(world, nil),
		stepping = {},           -- array of contacts currently active
	}, ContactManager)
end

function ContactManager:init()
	self.spatialHash.contactManager = self
	self.spatialHash.world = self.world
end

-- ── Contact creation / destruction ─────────────────────────────────────
function ContactManager:createContact(p0, p1)
	local t0 = p0.geometryType
	local t1 = p1.geometryType
	local BLOCK = Primitive.GeometryType.BLOCK
	local BALL  = Primitive.GeometryType.BALL

	if t0 == BALL and t1 == BALL then
		return Contact.BallBallContact.new(p0, p1)
	end
	if t0 == BALL and t1 == BLOCK then
		return Contact.BallBlockContact.new(p0, p1)
	elseif t0 == BLOCK and t1 == BALL then
		return Contact.BallBlockContact.new(p1, p0)
	end
	if t0 == BLOCK and t1 == BLOCK then
		return Contact.BlockBlockContact.new(p0, p1)
	end
	return nil
end

function ContactManager:onNewPair(p0, p1)
	if p0 == p1 then return end
	if Primitive.getContact(p0, p1) then return end

	local c = self:createContact(p0, p1)
	if c then
		self.world:insertContact(c)
	end
end

function ContactManager:onReleasePair(p0, p1)
	local c = Primitive.getContact(p0, p1)
	if c then
		self.world:destroyContact(c)
	end
end

-- ── Primitive lifecycle ────────────────────────────────────────────────
function ContactManager:onPrimitiveAdded(p)
	self.spatialHash:onPrimitiveAdded(p)
end

function ContactManager:onPrimitiveRemoved(p)
	self.spatialHash:onPrimitiveRemoved(p)
end

function ContactManager:onPrimitiveExtentsChanged(p)
	self.spatialHash:onPrimitiveExtentsChanged(p)
end

function ContactManager:onPrimitiveGeometryTypeChanged(p)
	-- Rebuild all contacts involving this primitive
	local toDestroy = {}
	local c = p:getFirstContact()
	while c do
		table.insert(toDestroy, c)
		c = p:getNextContact(c)
	end
	for _, c in ipairs(toDestroy) do
		self.world:destroyContact(c)
	end
	-- Spatial hash will re-discover adjacencies and create new contacts
	self.spatialHash:primitiveExtentsChanged(p)
end

-- ── Step ──────────────────────────────────────────────────────────────
-- Matches the C++ SeparateStage::stepWorld which iterates contacts and
-- calls contact->step(uiStepId). Contacts that return false from
-- stepContact() are "separating" — the C++ removes them from the stage,
-- which triggers onEdgeRemoving. We do the same.
function ContactManager:stepWorld(uiStepId)
	self.spatialHash:onAllPrimitivesMoved()

	local c = self.world.contacts.first
	while c do
		local nextC = c.next
		c:step(uiStepId)
		c = nextC
	end
end

function ContactManager:getSpatialHash()
	return self.spatialHash
end

-- Called by World:insertContact when a new Contact is created
function ContactManager:addToStepping(c)
	table.insert(self.stepping, c)
end

-- Called by World:destroyContact
function ContactManager:removeFromStepping(c)
	for i = #self.stepping, 1, -1 do
		if self.stepping[i] == c then
			table.remove(self.stepping, i)
			return
		end
	end
end

return ContactManager