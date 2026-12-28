-- Primitive.lua
-- Luau port of v8world/Primitive.cpp

local AABB            = require(script.Parent.Parent.util.AABB)
local Face            = require(script.Parent.Parent.util.Face)
local Extents         = require(script.Parent.Parent.util.Extents)
local EdgeList        = require(script.Parent.EdgeList)
local SurfaceData     = require(script.Parent.SurfaceData)
local Body            = require(script.Parent.Parent.v8kernel.Body)
local Constants       = require(script.Parent.Parent.v8kernel.Constants)
local Matrix3         = require(script.Parent.Parent.G3D.Matrix3)
local NormalIdHelpers = require(script.Parent.Parent.util.NormalId)
local Anchor = require(script.Parent.Anchor)

local Primitive = {}
Primitive.__index = Primitive

local GeometryType = { NONE = 0, BLOCK = 1, BALL = 2 }
Primitive.GeometryType = GeometryType

local SurfaceType = {
	NO_SURFACE = 0, GLUE = 1, WELD = 2, STUDS = 3, INLET = 4,
	SPAWN_deprecated = 5, ROTATE = 6, ROTATE_V = 7, ROTATE_P = 8,
	NUM_SURF_TYPES = 9,
}
Primitive.SurfaceType = SurfaceType

local NormalId = {
	NORM_X = 0, NORM_Y = 1, NORM_Z = 2,
	NORM_X_NEG = 3, NORM_Y_NEG = 4, NORM_Z_NEG = 5, NORM_UNDEFINED = 6,
}
Primitive.NormalId = NormalId

Primitive.disableSleep = false
Primitive.ignoreBool   = false

local BLOCK_FACE_TO_VERTEX = {
	{ 0, 2, 3, 1 }, { 0, 1, 5, 4 }, { 0, 4, 6, 2 },
	{ 4, 5, 7, 6 }, { 2, 6, 7, 3 }, { 1, 3, 7, 5 },
}
local BLOCK_FACE_VERTEX_TO_EDGE = {
	{ 4, 11, 5, 8 }, { 8, 3, 9, 0 }, { 0, 7, 1, 4 },
	{ 9, 6, 10, 7 }, { 1, 10, 2, 11 }, { 5, 2, 6, 3 },
}
local EDGE_VERTEX = {
	{ 0, 1 }, { 0, 2 }, { 0, 4 }, { 1, 3 }, { 1, 5 }, { 2, 3 },
	{ 2, 6 }, { 3, 7 }, { 4, 5 }, { 4, 6 }, { 5, 7 }, { 6, 7 },
}

function Primitive.new(part, geometryType)
	assert(typeof(part) == "Instance" and part:IsA("BasePart"), "Primitive needs a BasePart")
	assert(geometryType == GeometryType.BLOCK or geometryType == GeometryType.BALL,
		"Unsupported geometry type")

	local self = setmetatable({}, Primitive)

	self.part = part
	self.geometryType = geometryType
	self.linearVelocity  = Vector3.zero
	self.angularVelocity = Vector3.zero
	self.elasticity = 0.75
	self.friction   = 0.0
	self.dragging   = false
	self.anchored   = false
	self.canCollide = true
	self.canSleep   = true
	self.world = nil
	self.clump = nil
	self.clumpDepth = -1
	self.joints   = EdgeList.new()
	self.contacts = EdgeList.new()
	self.firstJoint   = nil
	self.firstContact = nil
	self.numJoints    = 0
	self.numContacts  = 0
	self.surfaceType = {}
	self.surfaceData = {}
	for i = 0, 5 do
		self.surfaceType[i] = SurfaceType.NO_SURFACE
		self.surfaceData[i] = nil
	end

	self._fuzzyExtents = nil
	self._fuzzyExtentsStateId = -2
	self._fuzzyExtentsBodyState = nil
	self._stateIndex = 0

	self.spatialNodes = nil
	self.oldSpatialMin = Vector3.new(0, 0, 0)
	self.oldSpatialMax = Vector3.new(0, 0, 0)

	self.owner = nil
	self.controller = nil
	self._anchorObject = nil

	self.body = Body.new()

	-- Mass and moment from geometry (matches C++ Primitive::setGridSize)
	local s = part.Size
	local volume, momentVec
	if geometryType == GeometryType.BALL then
		local r = s.X * 0.5
		volume = (4/3) * math.pi * r * r * r
		local I = 0.4 * volume * r * r
		momentVec = Vector3.new(I, I, I)
	else
		volume = s.X * s.Y * s.Z
		local w, h, d = s.X, s.Y, s.Z
		local area = ((w*d + h*d) + w*h) * 2
		local scaling = volume / (2 * area)
		local function axisMoment(X, Y, Z)
			return ((Z*Z*Y)*X + (Y*Y*Y*Z)/3 + (Z*Z*Z*Y)/3
				+ (Y*Y*Z)*X + (X*Y*Y*Y)/3 + (X*Z*Z*Z)/3) * scaling
		end
		momentVec = Vector3.new(
			axisMoment(w, h, d),
			axisMoment(h, d, w),
			axisMoment(d, w, h))
	end
	self.body:setMass(volume)
	self.body:setMoment(Matrix3.fromDiagonal(momentVec))
	self.body:setPv(part.CFrame, Vector3.zero, Vector3.zero)

	return self
end

-- ── Transform ──────────────────────────────────────────────────────────
function Primitive:getCoordinateFrame(): CFrame return self.body.pv end

function Primitive:setCoordinateFrame(cf: CFrame)
	if self.body then self.body:setCoordinateFrame(cf) end
	self.part.CFrame = cf
	if self.world then self.world:onPrimitiveExtentsChanged(self) end
	self:_bumpState()
end

function Primitive:getPosition(): Vector3 return self.body.pv.Position end
function Primitive:getRotation(): CFrame return self.body.pv.Rotation end
function Primitive:getGridSize(): Vector3 return self.part.Size end

function Primitive:setGridSize(size: Vector3)
	local cx = math.min(size.X, 512)
	local cy = math.min(size.Y, 512)
	local cz = math.min(size.Z, 512)
	if cx * cy * cz > 1e6 then cy = math.floor(1e6 / (cx * cz)) end
	local clipped = Vector3.new(cx, cy, cz)
	if clipped ~= self.part.Size then
		self.part.Size = clipped
		self._fuzzyExtentsStateId = -2
		self:_bumpState()
		-- Recompute mass and moment from geometry
		local s = clipped
		local volume, momentVec
		if self.geometryType == GeometryType.BALL then
			local r = s.X * 0.5
			volume = (4/3) * math.pi * r * r * r
			local I = 0.4 * volume * r * r
			momentVec = Vector3.new(I, I, I)
		else
			volume = s.X * s.Y * s.Z
			local w, h, d = s.X, s.Y, s.Z
			local area = ((w*d + h*d) + w*h) * 2
			local scaling = volume / (2 * area)
			local function axisMoment(X, Y, Z)
				return ((Z*Z*Y)*X + (Y*Y*Y*Z)/3 + (Z*Z*Z*Y)/3
					+ (Y*Y*Z)*X + (X*Y*Y*Y)/3 + (X*Z*Z*Z)/3) * scaling
			end
			momentVec = Vector3.new(
				axisMoment(w, h, d),
				axisMoment(h, d, w),
				axisMoment(d, w, h))
		end
		self.body:setMass(volume)
		self.body:setMoment(Matrix3.fromDiagonal(momentVec))
		if self.world then self.world:onPrimitiveExtentsChanged(self) end
	end
end

function Primitive:getBody() return self.body end
function Primitive:getPV() return self.body:getPV() end
function Primitive:GetCFrame() return self.body:GetCFrame() end
function Primitive:setPV(cf, linVel, angVel) self.body:setPv(cf, linVel, angVel) end

function Primitive:getVelocity(): (Vector3, Vector3)
	return self.linearVelocity, self.angularVelocity
end
function Primitive:setVelocity(lin: Vector3, ang: Vector3)
	self.linearVelocity = lin
	self.angularVelocity = ang
	self.body:setVelocity(lin, ang)
	self:_bumpState()
end
function Primitive:getLinearVelocity(): Vector3 return self.linearVelocity end
function Primitive:getAngularVelocity(): Vector3 return self.angularVelocity end

function Primitive:setAnchor(anchored, dragging)
	if dragging == nil then dragging = self.dragging end
	self.anchored = anchored
	self.dragging = dragging
	local exists = self._anchorObject ~= nil
	local want = anchored or dragging
	if want == exists then return end
	if want then
		assert(not self._anchorObject)
		self._anchorObject = require(script.Parent.Anchor).new(self)
		if self.world then self.world:onPrimitiveAddedAnchor(self) end
	else
		assert(self._anchorObject)
		if self.world then self.world:onPrimitiveRemovingAnchor(self) end
		self._anchorObject = nil
	end
end

function Primitive:getAnchor() return self._anchorObject ~= nil end
function Primitive:getAnchorObject() return self._anchorObject end

function Primitive:setDragging(dragging: boolean)
	if self.dragging ~= dragging then
		local oldDrag = (not self.dragging) and self.canCollide
		self.dragging = dragging
		self:setAnchor(self.anchored)
		if self.world then
			local newDrag = (not self.dragging) and self.canCollide
			if newDrag ~= oldDrag then self.world:onPrimitiveCanCollideChanged(self) end
		end
	end
end

function Primitive:setCanCollide(value: boolean)
	local oldDrag = (not self.dragging) and self.canCollide
	if self.canCollide ~= value then
		self.canCollide = value
		if self.world then
			local newDrag = (not self.dragging) and value
			if oldDrag ~= newDrag then self.world:onPrimitiveCanCollideChanged(self) end
		end
	end
end

function Primitive:setCanSleep(value: boolean)
	if self.canSleep ~= value then
		self.canSleep = value
		if self.world then self.world:onPrimitiveCanSleepChanged(self) end
	end
end
function Primitive:getCanSleep(): boolean return self.canSleep end

function Primitive:setFriction(f: number)
	if self.friction ~= f then
		self.friction = f
		if self.world then self.world:onPrimitiveContactParametersChanged(self) end
	end
end
function Primitive:getFriction(): number return self.friction end
function Primitive:getElasticity(): number return self.elasticity end
function Primitive:setElasticity(e: number)
	if self.elasticity ~= e then
		self.elasticity = e
		if self.world then self.world:onPrimitiveContactParametersChanged(self) end
	end
end

function Primitive:setController(c) self.controller = c end
function Primitive:getController() return self.controller end

function Primitive:getSurfaceType(id: number): number return self.surfaceType[id] end
function Primitive:setSurfaceType(id: number, st: number)
	if self.surfaceType[id] ~= st then self.surfaceType[id] = st end
end
function Primitive:getSurfaceData(id: number)
	local sd = self.surfaceData[id]
	if sd == nil then return SurfaceData.empty() end
	return sd
end
function Primitive:setSurfaceData(id: number, data)
	if self.surfaceData[id] == nil and (data == nil or data:isEmpty()) then return end
	if self.surfaceData[id] ~= nil and data ~= nil and self.surfaceData[id]:equals(data) then return end
	if data == nil or data:isEmpty() then self.surfaceData[id] = nil
	else self.surfaceData[id] = data end
end

function Primitive:getExtentsLocal()
	local half = self.part.Size * 0.5
	return Extents.new(-half, half)
end
function Primitive:getExtentsWorld()
	return self:getExtentsLocal():toWorldSpace(self:getCoordinateFrame())
end

function Primitive:getFaceInWorld(nId: number)
	return Face.fromExtentsSide(self:getExtentsLocal(), nId):toWorldSpace(self:getCoordinateFrame())
end
function Primitive:getFaceInObject(nId: number)
	return Face.fromExtentsSide(self:getExtentsLocal(), nId)
end
function Primitive:getFaceCoordInObject(nId: number): CFrame
	local size = self.part.Size
	local pos
	if nId == NormalId.NORM_X then pos = Vector3.new(size.X, size.Y/2, size.Z/2)
	elseif nId == NormalId.NORM_Y then pos = Vector3.new(size.X/2, size.Y, size.Z/2)
	elseif nId == NormalId.NORM_Z then pos = Vector3.new(size.X/2, size.Y/2, size.Z)
	elseif nId == NormalId.NORM_X_NEG then pos = Vector3.new(0, size.Y/2, size.Z/2)
	elseif nId == NormalId.NORM_Y_NEG then pos = Vector3.new(size.X/2, 0, size.Z/2)
	else pos = Vector3.new(size.X/2, size.Y/2, 0) end
	local centered = pos - size * 0.5
	local rot = NormalIdHelpers.normalIdToMatrix3(nId)
	return CFrame.new(centered) * rot
end

function Primitive:getRadius(): number
	if self.geometryType == GeometryType.BALL then return self.part.Size.X * 0.5
	else return (self.part.Size * 0.5).Magnitude end
end
function Primitive:getGridVolume(): number
	local s = self.part.Size
	if self.geometryType == GeometryType.BALL then
		local r = s.X * 0.5
		return (4/3) * math.pi * r * r * r
	else return s.X * s.Y * s.Z end
end
function Primitive:getPlanarSize(): number
	local s = self.part.Size
	if s.X < s.Y then
		if s.X < s.Z then return s.Y * s.Z else return s.Y * s.X end
	else
		if s.Y < s.Z then return s.X * s.Z else return s.X * s.Y end
	end
end
function Primitive:getJointK(): number
	return Constants.getJointK(self.part.Size, self.geometryType == GeometryType.BALL)
end

function Primitive.onNewTouch(p0, p1) end

-- ── Block geometry helpers ────────────────────────────────────────────
function Primitive:_getBlockVertices()
	local h = self.part.Size * 0.5
	return {
		Vector3.new( h.X,  h.Y,  h.Z), Vector3.new( h.X,  h.Y, -h.Z),
		Vector3.new( h.X, -h.Y,  h.Z), Vector3.new( h.X, -h.Y, -h.Z),
		Vector3.new(-h.X,  h.Y,  h.Z), Vector3.new(-h.X,  h.Y, -h.Z),
		Vector3.new(-h.X, -h.Y,  h.Z), Vector3.new(-h.X, -h.Y, -h.Z),
	}
end
function Primitive:getFaceVertex(nId: number, i: number): Vector3
	local v = self:_getBlockVertices()
	return v[BLOCK_FACE_TO_VERTEX[nId + 1][i + 1] + 1]
end
function Primitive:getEdgeVertex(edgeId: number): (Vector3, Vector3)
	local v = self:_getBlockVertices()
	local e = EDGE_VERTEX[edgeId + 1]
	if not e then return v[1], v[1] end
	return v[e[1] + 1], v[e[2] + 1]
end
function Primitive:faceVertexToEdge(nId: number, i: number): number
	return BLOCK_FACE_VERTEX_TO_EDGE[nId + 1][i + 1]
end
function Primitive:getEdgeNormal(edgeId: number): number
	if edgeId < 4 then return (edgeId % 2 == 0) and NormalId.NORM_X or NormalId.NORM_X_NEG
	elseif edgeId < 8 then return (edgeId % 2 == 0) and NormalId.NORM_Z or NormalId.NORM_Z_NEG
	else return (edgeId % 2 == 0) and NormalId.NORM_Y or NormalId.NORM_Y_NEG end
end
function Primitive:projectToFace(pos: Vector3): (Vector3, number)
	local half = self.part.Size * 0.5
	local cx, cy, cz = 0, 0, 0
	local count = 0
	if pos.X > half.X then cx = 1; count = count + 1
	elseif pos.X < -half.X then cx = -1; count = count + 1 end
	if pos.Y > half.Y then cy = 1; count = count + 1
	elseif pos.Y < -half.Y then cy = -1; count = count + 1 end
	if pos.Z > half.Z then cz = 1; count = count + 1
	elseif pos.Z < -half.Z then cz = -1; count = count + 1 end
	return Vector3.new(cx, cy, cz), count
end
function Primitive:getProjectedVertex(vertex: Vector3, normalId: number): Vector2
	if normalId == NormalId.NORM_X then return Vector2.new(vertex.Y, vertex.Z)
	elseif normalId == NormalId.NORM_Y then return Vector2.new(vertex.Z, vertex.X)
	elseif normalId == NormalId.NORM_Z then return Vector2.new(vertex.X, vertex.Y)
	elseif normalId == NormalId.NORM_X_NEG then return Vector2.new(vertex.Z, vertex.Y)
	elseif normalId == NormalId.NORM_Y_NEG then return Vector2.new(vertex.X, vertex.Z)
	else return Vector2.new(vertex.Y, vertex.X) end
end
function Primitive:getClosestEdge(rotation: CFrame, normalId: number, crossAxis: Vector3): number
	local localAxis = rotation:VectorToObjectSpace(crossAxis)
	local p = self:getProjectedVertex(localAxis, normalId)
	if p.Y > 0 then
		if p.X > 0 then return 0 else return 1 end
	else
		if p.X > 0 then return 3 else return 2 end
	end
end

-- ── Fuzzy extents ───────────────────────────────────────────────────────
function Primitive:computeFuzzyExtents()
	local cf = self.body.pv
	local half = self.part.Size * 0.5
	local ext = self:_worldAABB(cf.Position, half, cf)
	return ext:ExpandBy(0.01)
end
function Primitive:getFastFuzzyExtents()
	local bodyState = self.body.stateIndex
	if self._fuzzyExtentsBodyState ~= bodyState or self._fuzzyExtents == nil then
		self._fuzzyExtents = self:computeFuzzyExtents()
		self._fuzzyExtentsBodyState = bodyState
	end
	return self._fuzzyExtents
end
function Primitive:_worldAABB(center: Vector3, half: Vector3, rot: CFrame)
	local xs = { -half.X, half.X }
	local ys = { -half.Y, half.Y }
	local zs = { -half.Z, half.Z }
	local minX, minY, minZ =  math.huge,  math.huge,  math.huge
	local maxX, maxY, maxZ = -math.huge, -math.huge, -math.huge
	for i = 1, 2 do
		for j = 1, 2 do
			for k = 1, 2 do
				local w = center + rot:VectorToWorldSpace(Vector3.new(xs[i], ys[j], zs[k]))
				minX = math.min(minX, w.X); maxX = math.max(maxX, w.X)
				minY = math.min(minY, w.Y); maxY = math.max(maxY, w.Y)
				minZ = math.min(minZ, w.Z); maxZ = math.max(maxZ, w.Z)
			end
		end
	end
	return AABB.new(Vector3.new(minX, minY, minZ), Vector3.new(maxX, maxY, maxZ))
end

-- ── Hit testing ─────────────────────────────────────────────────────────
function Primitive:hitTest(worldRay: Ray): (boolean, Vector3, boolean)
	local localRay = self.body.pv:ToObjectSpace(worldRay)
	if self.geometryType == GeometryType.BALL then return self:_hitTestSphere(localRay)
	else return self:_hitTestBlock(localRay) end
end
function Primitive:_hitTestSphere(localRay: Ray): (boolean, Vector3, boolean)
	local r = self.part.Size.X * 0.5
	local o, d = localRay.Origin, localRay.Direction
	local oo, od, dd = o:Dot(o), o:Dot(d), d:Dot(d)
	local rr = r * r
	local inside = oo <= rr
	local a, b, c = dd, 2 * od, oo - rr
	local disc = b*b - 4*a*c
	if disc < 0 then return false, Vector3.zero, inside end
	local sq = math.sqrt(disc)
	local t1 = (-b - sq) / (2*a)
	local t2 = (-b + sq) / (2*a)
	local t
	if t1 >= 0 then t = t1 elseif t2 >= 0 then t = t2
	else return false, Vector3.zero, inside end
	return true, self.body.pv:PointToWorldSpace(o + d * t), inside
end
function Primitive:_hitTestBlock(localRay: Ray): (boolean, Vector3, boolean)
	local half = self.part.Size * 0.5
	local o, d = localRay.Origin, localRay.Direction
	local tmin, tmax = -math.huge, math.huge
	local axes = { "X", "Y", "Z" }
	for _, ax in ipairs(axes) do
		local oo, dd, hh = o[ax], d[ax], half[ax]
		if math.abs(dd) < 1e-9 then
			if oo < -hh or oo > hh then return false, Vector3.zero, false end
		else
			local t1 = (-hh - oo) / dd
			local t2 = ( hh - oo) / dd
			if t1 > t2 then t1, t2 = t2, t1 end
			if t1 > tmin then tmin = t1 end
			if t2 < tmax then tmax = t2 end
		end
	end
	if tmin > tmax or tmax < 0 then return false, Vector3.zero, false end
	local inside = (o.X >= -half.X and o.X <= half.X
		and o.Y >= -half.Y and o.Y <= half.Y
		and o.Z >= -half.Z and o.Z <= half.Z)
	local t
	if tmin >= 0 then t = tmin elseif tmax >= 0 then t = tmax
	else return false, Vector3.zero, inside end
	local worldHit = self.body.pv:PointToWorldSpace(o + d * t)
	return true, worldHit, false
end

function Primitive.aaBoxCollide(p0, p1): boolean
	local d = p0:getPosition() - p1:getPosition()
	local r0 = p0:getRadius()
	local r1 = p1:getRadius()
	if r0 + r1 < math.max(math.abs(d.X), math.max(math.abs(d.Y), math.abs(d.Z))) then
		return false
	end
	return p0:getFastFuzzyExtents():Overlaps(p1:getFastFuzzyExtents())
end

-- ── Edge list accessors ─────────────────────────────────────────────────
function Primitive:getNumJoints2(): number return self.joints.num end
function Primitive:getNumContacts(): number return self.contacts.num end
function Primitive:getNumEdges(): number return self.joints.num + self.contacts.num end
function Primitive:hasEdge(): boolean
	return self.joints.first ~= nil or self.contacts.first ~= nil
end
function Primitive:getFirstEdge()
	return self.joints.first or self.contacts.first
end
function Primitive:getNextEdge(e)
	local nextE = e:getNext(self)
	if nextE then return nextE end
	if e:getEdgeType() == 0 then return self.contacts.first end
	return nil
end
function Primitive:getFirstJoint() return self.joints.first end
function Primitive:getNextJoint(j) return j:getNext(self) end
function Primitive:getFirstContact() return self.contacts.first end
function Primitive:getNextContact(c) return c:getNext(self) end
local function isRigidJointEdge(e)
	return e:getEdgeType() == 0 and (e:getJointType() == 6 or e:getJointType() == 7)
end
function Primitive:getFirstRigidAt(start)
	local e = start
	while e do
		if isRigidJointEdge(e) then return e end
		e = self:getNextEdge(e)
	end
	return nil
end
function Primitive:getFirstRigid() return self:getFirstRigidAt(self:getFirstEdge()) end
function Primitive:getNextRigid(prev) return self:getFirstRigidAt(self:getNextEdge(prev)) end

function Primitive.getJoint(p0, p1)
	local least = (p0:getNumJoints2() < p1:getNumJoints2()) and p0 or p1
	local j = least:getFirstJoint()
	while j do
		local a, b = j:getPrimitive(0), j:getPrimitive(1)
		if (a == p0 and b == p1) or (a == p1 and b == p0) then return j end
		j = least:getNextJoint(j)
	end
	return nil
end
function Primitive.getContact(p0, p1)
	local least = (p0:getNumContacts() < p1:getNumContacts()) and p0 or p1
	local c = least:getFirstContact()
	while c do
		local a, b = c:getPrimitive(0), c:getPrimitive(1)
		if (a == p0 and b == p1) or (a == p1 and b == p0) then return c end
		c = least:getNextContact(c)
	end
	return nil
end

function Primitive.insertEdge(e)
	local p0 = e:getPrimitive(0)
	local p1 = e:getPrimitive(1)
	if e:getEdgeType() == 0 then
		EdgeList.insertEdge(p0, e, p0.joints)
		if p1 then EdgeList.insertEdge(p1, e, p1.joints) end
	else
		EdgeList.insertEdge(p0, e, p0.contacts)
		EdgeList.insertEdge(p1, e, p1.contacts)
	end
end
function Primitive.removeEdge(e)
	local p0 = e:getPrimitive(0)
	local p1 = e:getPrimitive(1)
	if e:getEdgeType() == 0 then
		EdgeList.removeEdge(p0, e, p0.joints)
		if p1 then EdgeList.removeEdge(p1, e, p1.joints) end
	else
		EdgeList.removeEdge(p0, e, p0.contacts)
		EdgeList.removeEdge(p1, e, p1.contacts)
	end
end

function Primitive:getAssembly() return self.clump and self.clump.assembly or nil end
function Primitive:getMainPrimitive()
	local a = self:getAssembly()
	return a and a:getMainPrimitive() or nil
end
function Primitive:notifyMoved() self:_bumpState() end
function Primitive:setClump(c) if c ~= self.clump then self.clump = c end end
function Primitive:getClump() return self.clump end
function Primitive:setClumpDepth(d: number) self.clumpDepth = d end
function Primitive:getClumpDepth(): number return self.clumpDepth end

function Primitive:_bumpState()
	self._stateIndex = self._stateIndex + 1
	self._fuzzyExtentsStateId = -2
	self._fuzzyExtentsBodyState = nil
end

function Primitive:destroy()
	self.world = nil
	self.clump = nil
	self.part = nil
end

return Primitive