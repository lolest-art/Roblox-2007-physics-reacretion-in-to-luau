-- SpatialHash.lua
-- Port of v8world/SpatialHash.h + SpatialHash.cpp
-- Hash grid over primitive AABBs.

local AABB      = require(script.Parent.Parent.util.AABB)
local Primitive = require(script.Parent.Primitive)

local SpatialHash = {}
SpatialHash.__index = SpatialHash

local HASH_GRID_SIZE = 8.0
local NUM_BUCKETS = 0x10000

-- ── SpatialNode ────────────────────────────────────────────────────────
local SpatialNode = {}
SpatialNode.__index = SpatialNode

function SpatialNode.new(primitive, gridId, hashId)
	return setmetatable({
		primitive = primitive,
		gridId = gridId,
		hashId = hashId,
		nextHashLink = nil,
		nextPrimitiveLink = nil,
		prevPrimitiveLink = nil,
	}, SpatialNode)
end

-- ── SpatialHash ────────────────────────────────────────────────────────
function SpatialHash.new(world, contactManager)
	local self = setmetatable({
		world = world,
		contactManager = contactManager,
		nodes = {},
		extraNodes = nil,
		nodesOut = 0,
		maxBucket = 0,
	}, SpatialHash)
	for i = 0, NUM_BUCKETS - 1 do
		self.nodes[i] = nil
	end
	return self
end

local function getHash(grid)
	local result = grid.X * -0xba3
		+ grid.Y * 0x409f
		+ grid.Z * -0x49
	result = bit32.band(result, NUM_BUCKETS - 1)
	return result
end

local function realToHashGrid(p)
	return Vector3.new(
		math.floor(p.X * 0.125),
		math.floor(p.Y * 0.125),
		math.floor(p.Z * 0.125))
end

local function hashGridToReal(h)
	return h * 8.0
end

local function computeMinMax(extents)
	local minG = realToHashGrid(extents.min)
	local maxG = realToHashGrid(extents.max)
	return Vector3.new(math.floor(minG.X), math.floor(minG.Y), math.floor(minG.Z)),
		Vector3.new(math.floor(maxG.X), math.floor(maxG.Y), math.floor(maxG.Z))
end

function SpatialHash:_newNode()
	local node = self.extraNodes
	if node then
		self.extraNodes = node.nextHashLink
	else
		node = SpatialNode.new(nil, nil, 0)
	end
	self.nodesOut = self.nodesOut + 1
	return node
end

function SpatialHash:_returnNode(node)
	node.nextHashLink = self.extraNodes
	self.extraNodes = node
	self.nodesOut = self.nodesOut - 1
end

function SpatialHash:_addNode(p, grid)
	local hashId = getHash(grid)
	local node = self:_newNode()

	node.primitive = p
	node.gridId = grid
	node.hashId = hashId

	local oldHead = p.spatialNodes
	p.spatialNodes = node
	node.nextPrimitiveLink = oldHead
	node.prevPrimitiveLink = nil
	if oldHead then
		oldHead.prevPrimitiveLink = node
	end

	local bucketHead = self.nodes[hashId]
	node.nextHashLink = bucketHead
	self.nodes[hashId] = node

	local numNodes = 1
	local linkedNode = bucketHead
	while linkedNode do
		numNodes = numNodes + 1
		local linkedP = linkedNode.primitive
		if linkedP ~= p and linkedNode.gridId == grid then
			if not Primitive.getContact(p, linkedP) then
				self.contactManager:onNewPair(p, linkedP)
			end
		end
		linkedNode = linkedNode.nextHashLink
	end

	self.maxBucket = math.max(self.maxBucket, numNodes)
end

function SpatialHash:_destroyNode(node)
	local nextP = node.nextPrimitiveLink
	local prevP = node.prevPrimitiveLink
	if nextP then nextP.prevPrimitiveLink = prevP end
	if prevP then prevP.nextPrimitiveLink = nextP
	else node.primitive.spatialNodes = nextP end

	local hashId = node.hashId
	local prev = nil
	local cur = self.nodes[hashId]
	while cur and cur ~= node do
		prev = cur
		cur = cur.nextHashLink
	end
	if cur then
		if prev then prev.nextHashLink = cur.nextHashLink
		else self.nodes[hashId] = cur.nextHashLink end
	end

	self:_returnNode(node)
end

-- `change`, `oldBox`, `newBox` are ALL in grid space.
function SpatialHash:_changeMinMax(p, change, oldBox, newBox)
	local minX = math.floor(change.min.X)
	local minY = math.floor(change.min.Y)
	local minZ = math.floor(change.min.Z)
	local maxX = math.floor(change.max.X)
	local maxY = math.floor(change.max.Y)
	local maxZ = math.floor(change.max.Z)

	for i = minX, maxX do
		for j = minY, maxY do
			for k = minZ, maxZ do
				local cell = Vector3.new(i, j, k)
				local inNew = newBox:Contains(cell)
				local inOld = oldBox:Contains(cell)

				if inNew and not inOld then
					self:_addNode(p, cell)
				elseif not inNew and inOld then
					local n = p.spatialNodes
					while n do
						if n.gridId == cell then
							self:_destroyNode(n)
							break
						end
						n = n.nextPrimitiveLink
					end
				end
			end
		end
	end
end

function SpatialHash:primitiveExtentsChanged(p)
	local newMin, newMax = computeMinMax(p:getFastFuzzyExtents())
	local newVec = Vector3.new(newMin.X, newMin.Y, newMin.Z)
	local oldVec = Vector3.new(p.oldSpatialMin.X, p.oldSpatialMin.Y, p.oldSpatialMin.Z)

	if newVec ~= oldVec or newMax ~= p.oldSpatialMax then
		local newBox = AABB.new(newMin, newMax)
		local oldBox = AABB.new(p.oldSpatialMin, p.oldSpatialMax)

		if newBox:Overlaps(oldBox) then
			local unionMin = Vector3.new(
				math.min(newMin.X, p.oldSpatialMin.X),
				math.min(newMin.Y, p.oldSpatialMin.Y),
				math.min(newMin.Z, p.oldSpatialMin.Z))
			local unionMax = Vector3.new(
				math.max(newMax.X, p.oldSpatialMax.X),
				math.max(newMax.Y, p.oldSpatialMax.Y),
				math.max(newMax.Z, p.oldSpatialMax.Z))
			local unionBox = AABB.new(unionMin, unionMax)
			self:_changeMinMax(p, unionBox, oldBox, newBox)
		else
			self:_changeMinMax(p, oldBox, oldBox, newBox)
			self:_changeMinMax(p, newBox, oldBox, newBox)
		end

		p.oldSpatialMin = newMin
		p.oldSpatialMax = newMax
	end
end

function SpatialHash:onPrimitiveAdded(p)
	p.spatialNodes = nil
	local newMin, newMax = computeMinMax(p:getFastFuzzyExtents())
	p.oldSpatialMin = newMin
	p.oldSpatialMax = newMax

	for i = newMin.X, newMax.X do
		for j = newMin.Y, newMax.Y do
			for k = newMin.Z, newMax.Z do
				self:_addNode(p, Vector3.new(i, j, k))
			end
		end
	end
end

function SpatialHash:onPrimitiveRemoved(p)
	while p.spatialNodes do
		self:_destroyNode(p.spatialNodes)
	end
end

function SpatialHash:onPrimitiveExtentsChanged(p)
	self:primitiveExtentsChanged(p)
end

function SpatialHash:onAllPrimitivesMoved()
	local prims = self.world.primitives
	for i = 1, #prims do
		local p = prims[i]
		if p then
			self:primitiveExtentsChanged(p)
		end
	end
end

function SpatialHash:getNodesOut() return self.nodesOut end
function SpatialHash:getMaxBucket() return self.maxBucket end

function SpatialHash:getPrimitivesTouchingExtents(extents, ignore, result)
	local minG, maxG = computeMinMax(extents)
	local minX, minY, minZ = math.floor(minG.X), math.floor(minG.Y), math.floor(minG.Z)
	local maxX, maxY, maxZ = math.floor(maxG.X), math.floor(maxG.Y), math.floor(maxG.Z)

	for i = minX, maxX do
		for j = minY, maxY do
			for k = minZ, maxZ do
				local cell = Vector3.new(i, j, k)
				local hashId = getHash(cell)
				local node = self.nodes[hashId]
				while node do
					if node.gridId == cell then
						local p = node.primitive
						if p ~= ignore and not result:contains(p) then
							if extents:Overlaps(p:getFastFuzzyExtents()) then
								result:append(p)
							end
						end
					end
					node = node.nextHashLink
				end
			end
		end
	end
end

return SpatialHash