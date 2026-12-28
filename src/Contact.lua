-- Contact.lua
-- Port of v8world/Contact.h + Contact.cpp
-- Contains: Contact (base), BallBallContact, BallBlockContact, BlockBlockContact.

local Edge            = require(script.Parent.Edge)
local Primitive       = require(script.Parent.Primitive)
local Connector       = require(script.Parent.Parent.v8kernel.Connector)
local Constants       = require(script.Parent.Parent.v8kernel.Constants)
local Pair            = require(script.Parent.Parent.v8kernel.Pair)
local NormalIdHelpers = require(script.Parent.Parent.util.NormalId)

local GeoPairType = Pair.GeoPairType

-- ═══════════════════════════════════════════════════════════════════════
-- Contact (abstract base)
-- ═══════════════════════════════════════════════════════════════════════
local Contact = setmetatable({}, { __index = Edge })
Contact.__index = Contact

Contact.contactPairMatches = 0
Contact.contactPairMisses  = 0

function Contact.new(prim0, prim1)
	local self = setmetatable(Edge.new(prim0, prim1), Contact)
	self.jointK = 0
	self.elasticJointK = 0
	self.lastContactStep = -1
	self.steppingIndex = -1
	self.kFriction = 0
	return self
end

function Contact:getEdgeType(): number return Edge.EdgeType.CONTACT end

function Contact:getSteppingIndex(): number return self.steppingIndex end
function Contact:setSteppingIndex(i: number) self.steppingIndex = i end

function Contact:deleteAllConnectors() error("Contact:deleteAllConnectors abstract") end
function Contact:stepContact(): boolean error("Contact:stepContact abstract") end
function Contact:computeIsColliding(_overlapIgnored: number): boolean error("Contact:computeIsColliding abstract") end

function Contact:getBody(i: number) return self:getPrimitive(i):getBody() end

function Contact:createConnector()
	local c = Connector.ContactConnector.new(self.jointK, self.elasticJointK, self.kFriction)
	self:getKernel():insertConnector(c)
	return c
end

function Contact:deleteConnector(c)
	if c then
		local kernel = self:getKernel()
		if kernel then kernel:removeConnector(c) end
	end
end

function Contact:onPrimitiveContactParametersChanged()
	local p0 = self:getPrimitive(0)
	local p1 = self:getPrimitive(1)
	self.kFriction = math.min(p0:getFriction(), p1:getFriction())
	local elasticity = math.min(p0:getElasticity(), p1:getElasticity())
	self.jointK = math.min(p0:getJointK(), p1:getJointK())
	self.elasticJointK = Constants.getElasticMultiplier(elasticity) * self.jointK
end

function Contact:computeIsAdjacent(spaceAllowed: number): boolean
	if self:computeIsColliding(spaceAllowed) then return false end
	return self:computeIsColliding(-spaceAllowed)
end

function Contact:step(uiStepId: number): boolean
	local result = self:stepContact()
	if result then
		if self.lastContactStep == -1 then
			Primitive.onNewTouch(self:getPrimitive(0), self:getPrimitive(1))
		end
		self.lastContactStep = uiStepId
	elseif self.lastContactStep < uiStepId then
		self.lastContactStep = -1
	end
	return result
end

function Contact:putInKernel(kernel)
	Edge.putInKernel(self, kernel)
	self:onPrimitiveContactParametersChanged()
end

function Contact:removeFromKernel()
	self:deleteAllConnectors()
	Edge.removeFromKernel(self)
end

function Contact.isContact(e) return e:getEdgeType() == Edge.EdgeType.CONTACT end

-- ═══════════════════════════════════════════════════════════════════════
-- BallBallContact
-- ═══════════════════════════════════════════════════════════════════════
local BallBallContact = setmetatable({}, { __index = Contact })
BallBallContact.__index = BallBallContact

function BallBallContact.new(p0, p1)
	local self = setmetatable(Contact.new(p0, p1), BallBallContact)
	self.ballBallConnector = nil
	return self
end

function BallBallContact:ballRadius(i: number) return self:getPrimitive(i):getRadius() end

function BallBallContact:computeIsColliding(overlapIgnored: number): boolean
	local b0r = self:ballRadius(0)
	local b1r = self:ballRadius(1)
	local p0 = self:getPrimitive(0):getBody().pv.Position
	local p1 = self:getPrimitive(1):getBody().pv.Position
	local delta = p1 - p0
	local rsum = b0r + b1r
	local longest = math.max(math.abs(delta.X), math.max(math.abs(delta.Y), math.abs(delta.Z)))
	if rsum > longest then
		return delta.Magnitude < (rsum - overlapIgnored)
	end
	return false
end

function BallBallContact:stepContact(): boolean
	if self:computeIsColliding(0) then
		if self:inKernel() then
			if not self.ballBallConnector then
				self.ballBallConnector = self:createConnector()
			end
			self.ballBallConnector:setBallBall(
				self:getPrimitive(0):getBody(), self:getPrimitive(1):getBody(),
				self:ballRadius(0), self:ballRadius(1))
		end
		return true
	else
		self:deleteAllConnectors()
	end
	return false
end

function BallBallContact:deleteAllConnectors()
	if self.ballBallConnector then
		self:deleteConnector(self.ballBallConnector)
		self.ballBallConnector = nil
	end
end

-- ═══════════════════════════════════════════════════════════════════════
-- BallBlockContact
-- ═══════════════════════════════════════════════════════════════════════
local BallBlockContact = setmetatable({}, { __index = Contact })
BallBlockContact.__index = BallBlockContact

function BallBlockContact.new(p0, p1)
	local self = setmetatable(Contact.new(p0, p1), BallBlockContact)
	self.ballBlockConnector = nil
	return self
end

function BallBlockContact:ballPrim() return self:getPrimitive(0) end
function BallBlockContact:blockPrim() return self:getPrimitive(1) end

function BallBlockContact:_computeClip(ballPosLocal: Vector3, half: Vector3): Vector3
	local cx, cy, cz = 0, 0, 0
	if ballPosLocal.X > half.X then cx = 1
	elseif ballPosLocal.X < -half.X then cx = -1 end
	if ballPosLocal.Y > half.Y then cy = 1
	elseif ballPosLocal.Y < -half.Y then cy = -1 end
	if ballPosLocal.Z > half.Z then cz = 1
	elseif ballPosLocal.Z < -half.Z then cz = -1 end
	return Vector3.new(cx, cy, cz)
end

function BallBlockContact:_featureFromClip(clip: Vector3, half: Vector3)
	local clipped = { X = clip.X ~= 0, Y = clip.Y ~= 0, Z = clip.Z ~= 0 }
	local onBorder = 0
	if clipped.X then onBorder = onBorder + 1 end
	if clipped.Y then onBorder = onBorder + 1 end
	if clipped.Z then onBorder = onBorder + 1 end

	local offset = Vector3.new(
		(clip.X ~= 0) and (half.X * clip.X) or 0,
		(clip.Y ~= 0) and (half.Y * clip.Y) or 0,
		(clip.Z ~= 0) and (half.Z * clip.Z) or 0)

	local normalId
	if onBorder == 1 then
		if clipped.X then normalId = (clip.X > 0) and NormalIdHelpers.NORM_X or NormalIdHelpers.NORM_X_NEG
		elseif clipped.Y then normalId = (clip.Y > 0) and NormalIdHelpers.NORM_Y or NormalIdHelpers.NORM_Y_NEG
		else normalId = (clip.Z > 0) and NormalIdHelpers.NORM_Z or NormalIdHelpers.NORM_Z_NEG end
	elseif onBorder == 2 then
		if clipped.X then normalId = (clip.X > 0) and NormalIdHelpers.NORM_X or NormalIdHelpers.NORM_X_NEG
		elseif clipped.Y then normalId = (clip.Y > 0) and NormalIdHelpers.NORM_Y or NormalIdHelpers.NORM_Y_NEG
		else normalId = (clip.Z > 0) and NormalIdHelpers.NORM_Z or NormalIdHelpers.NORM_Z_NEG end
	else
		normalId = (clip.X > 0) and NormalIdHelpers.NORM_X or NormalIdHelpers.NORM_X_NEG
	end

	return onBorder, normalId, offset
end

function BallBlockContact:computeIsColliding(overlapIgnored: number): boolean
	local ball = self:ballPrim()
	local block = self:blockPrim()
	if not Primitive.aaBoxCollide(ball, block) then return false end

	local ballPos = ball:getBody().pv.Position
	local blockCF = block:getBody().pv
	local half = block:getGridSize() * 0.5
	local ballRadius = ball:getRadius()

	local ballPosLocal = blockCF:PointToObjectSpace(ballPos)
	local clip = self:_computeClip(ballPosLocal, half)

	local closest = Vector3.new(
		math.clamp(ballPosLocal.X, -half.X, half.X),
		math.clamp(ballPosLocal.Y, -half.Y, half.Y),
		math.clamp(ballPosLocal.Z, -half.Z, half.Z))
	local distToBall = (ballPosLocal - closest).Magnitude

	if clip.X == 0 and clip.Y == 0 and clip.Z == 0 then return true end
	return distToBall < (ballRadius - overlapIgnored)
end

function BallBlockContact:stepContact(): boolean
	local ball = self:ballPrim()
	local block = self:blockPrim()

	if self:computeIsColliding(0) then
		if self:inKernel() then
			if not self.ballBlockConnector then
				self.ballBlockConnector = self:createConnector()
			end

			local ballPos = ball:getBody().pv.Position
			local blockCF = block:getBody().pv
			local half = block:getGridSize() * 0.5
			local ballRadius = ball:getRadius()

			local ballPosLocal = blockCF:PointToObjectSpace(ballPos)
			local clip = self:_computeClip(ballPosLocal, half)
			local onBorder, normalId, offset = self:_featureFromClip(clip, half)

			if onBorder == 0 then
				local penX = half.X - math.abs(ballPosLocal.X)
				local penY = half.Y - math.abs(ballPosLocal.Y)
				local penZ = half.Z - math.abs(ballPosLocal.Z)
				local minPen = math.min(penX, penY, penZ)
				local faceNormalId, faceOffset
				if minPen == penX then
					faceNormalId = (ballPosLocal.X > 0) and NormalIdHelpers.NORM_X or NormalIdHelpers.NORM_X_NEG
					faceOffset = Vector3.new((ballPosLocal.X > 0) and half.X or -half.X, 0, 0)
				elseif minPen == penY then
					faceNormalId = (ballPosLocal.Y > 0) and NormalIdHelpers.NORM_Y or NormalIdHelpers.NORM_Y_NEG
					faceOffset = Vector3.new(0, (ballPosLocal.Y > 0) and half.Y or -half.Y, 0)
				else
					faceNormalId = (ballPosLocal.Z > 0) and NormalIdHelpers.NORM_Z or NormalIdHelpers.NORM_Z_NEG
					faceOffset = Vector3.new(0, 0, (ballPosLocal.Z > 0) and half.Z or -half.Z)
				end
				self.ballBlockConnector:setBallBlock(ball:getBody(), block:getBody(), ballRadius, faceOffset, faceNormalId, GeoPairType.BALL_PLANE_PAIR)
			elseif onBorder == 1 then
				self.ballBlockConnector:setBallBlock(ball:getBody(), block:getBody(), ballRadius, offset, normalId, GeoPairType.BALL_PLANE_PAIR)
			elseif onBorder == 2 then
				self.ballBlockConnector:setBallBlock(ball:getBody(), block:getBody(), ballRadius, offset, normalId, GeoPairType.BALL_EDGE_PAIR)
			else
				self.ballBlockConnector:setBallBlock(ball:getBody(), block:getBody(), ballRadius, offset, normalId, GeoPairType.BALL_POINT_PAIR)
			end
		end
		return true
	else
		self:deleteAllConnectors()
	end
	return false
end

function BallBlockContact:deleteAllConnectors()
	if self.ballBlockConnector then
		self:deleteConnector(self.ballBlockConnector)
		self.ballBlockConnector = nil
	end
end

-- ═══════════════════════════════════════════════════════════════════════
-- BlockBlockContact
-- ═══════════════════════════════════════════════════════════════════════





-- ═══════════════════════════════════════════════════════════════════════
-- BlockBlockContact
-- ═══════════════════════════════════════════════════════════════════════
local BlockBlockContact = setmetatable({}, { __index = Contact })
BlockBlockContact.__index = BlockBlockContact

function BlockBlockContact.new(p0, p1)
	local self = setmetatable(Contact.new(p0, p1), BlockBlockContact)
	self.connectors = {}
	self.matched = {}
	self.separatingAxisId = 0
	self.separatingBodyId = 0
	self.feature = { -1, -1 }
	self.bPlane = 0
	self.bOther = 0
	self.planeID = 0
	self.otherPlaneID = 0
	return self
end

function BlockBlockContact:block(i: number) return self:getPrimitive(i) end

function BlockBlockContact:computeIsColliding(_overlapIgnored: number): boolean
	return Primitive.aaBoxCollide(self:block(0), self:block(1))
end

-- SAT: find the deepest penetration axis.
-- Returns (planeContact: boolean, ok: boolean)
function BlockBlockContact:getBestPlaneEdge(overlapIgnored: number): (boolean, boolean)
	local bestPlaneLength = math.huge
	local bestEdgeLength  = math.huge
	local bestFeature     = { -1, -1 }
	local planeContact    = false

	local lastFeature = { self.feature[1], self.feature[2] }
	local checkLastFeature = (lastFeature[1] >= 0 and lastFeature[1] < 6)
		or (lastFeature[2] >= 0 and lastFeature[2] < 6)
	local lastPlaneLength = math.huge

	local half0 = self:block(0):getGridSize() * 0.5
	local half1 = self:block(1):getGridSize() * 0.5
	local prim0PV = self:block(0):getBody().pv
	local prim1PV = self:block(1):getBody().pv

	local r0 = prim0PV.Rotation
	local r1 = prim1PV.Rotation
	local ax0 = { r0.RightVector, r0.UpVector, -r0.LookVector }
	local ax1 = { r1.RightVector, r1.UpVector, -r1.LookVector }
	local half0v = { half0.X, half0.Y, half0.Z }
	local half1v = { half1.X, half1.Y, half1.Z }

	local function projectHalf(rotAxes, halfV, axis)
		return math.abs(rotAxes[1]:Dot(axis)) * halfV[1]
			+ math.abs(rotAxes[2]:Dot(axis)) * halfV[2]
			+ math.abs(rotAxes[3]:Dot(axis)) * halfV[3]
	end

	local function bodyAxes(baseId)
		if baseId == 0 then
			return {
				{ id = 0, dir = ax0[1] },
				{ id = 1, dir = ax0[2] },
				{ id = 2, dir = ax0[3] },
			}
		else
			return {
				{ id = 0, dir = ax1[1] },
				{ id = 1, dir = ax1[2] },
				{ id = 2, dir = ax1[3] },
			}
		end
	end

	-- ── Face axes (6): per-body delta sign, with hysteresis ────────────
	for baseId = 0, 1 do
		local testId  = 1 - baseId
		local basePos = (baseId == 0) and prim0PV.Position or prim1PV.Position
		local testPos = (baseId == 0) and prim1PV.Position or prim0PV.Position
		local delta   = testPos - basePos   -- points base→test
		local axes    = bodyAxes(baseId)

		for _, fa in ipairs(axes) do
			local axis = fa.dir
			local proj0 = projectHalf(ax0, half0v, axis)
			local proj1 = projectHalf(ax1, half1v, axis)
			local dist  = math.abs(delta:Dot(axis))
			local overlap = proj0 + proj1 - dist

			if overlap <= overlapIgnored then
				return false, false    -- separating axis
			end

			if overlap < bestPlaneLength then
				bestPlaneLength = overlap
				local sign = delta:Dot(axis) > 0
				bestFeature[baseId + 1] = sign and fa.id or (fa.id + 3)
				bestFeature[testId + 1] = -1
				planeContact = true

				if checkLastFeature and (lastFeature[baseId + 1] % 3 == fa.id) then
					lastPlaneLength = overlap
				end
			end
		end
	end

	-- ── Hysteresis: keep previous plane unless new one is >1% better ──
	if checkLastFeature then
		if bestFeature[1] ~= lastFeature[1] or bestFeature[2] ~= lastFeature[2] then
			if not (bestPlaneLength * 1.01 < lastPlaneLength) then
				bestPlaneLength = lastPlaneLength
				bestFeature[1]  = lastFeature[1]
				bestFeature[2]  = lastFeature[2]
			end
		end
	end

	-- ── Edge-edge cross axes (9) ───────────────────────────────────────
	local p0p1 = prim1PV.Position - prim0PV.Position

	for i = 0, 2 do
		local a0 = ax0[i + 1]
		for j = 0, 2 do
			local a1 = ax1[j + 1]
			local cross = a0:Cross(a1)
			local crossMag = cross.Magnitude

			-- C++: `if (crossAxis.unitize() <= 0.001f) return planeContact;`
			-- Degenerate (parallel edges) → stop checking cross axes, return
			-- whatever plane result we have so far. NOTE: returns planeContact,
			-- not false.
			if crossMag <= 0.001 then
				self.feature[1] = bestFeature[1]
				self.feature[2] = bestFeature[2]
				return planeContact, true
			end

			cross = cross / crossMag
			local proj0 = projectHalf(ax0, half0v, cross)
			local proj1 = projectHalf(ax1, half1v, cross)
			local dist  = math.abs(p0p1:Dot(cross))
			local overlap = proj0 + proj1 - dist

			if overlap <= overlapIgnored then
				return false, false
			end

			if overlap < bestEdgeLength then
				bestEdgeLength = overlap
				if overlap * 10 < bestPlaneLength then
					if p0p1:Dot(cross) > 0 then
						bestFeature[1] = self:block(0):getClosestEdge(prim0PV.Rotation, i, cross) + 6
						bestFeature[2] = self:block(1):getClosestEdge(prim1PV.Rotation, j, -cross) + 6
					else
						bestFeature[1] = self:block(0):getClosestEdge(prim0PV.Rotation, i, -cross) + 6
						bestFeature[2] = self:block(1):getClosestEdge(prim1PV.Rotation, j, cross) + 6
					end
					planeContact = false
				end
			end
		end
	end

	self.feature[1] = bestFeature[1]
	self.feature[2] = bestFeature[2]
	return planeContact, true
end

function BlockBlockContact:computePlaneContact(): number
	if self.feature[1] >= 0 and self.feature[1] < 6 then
		self.planeID = self.feature[1]
		self.bPlane  = 0
		self.bOther  = 1
	else
		self.planeID = self.feature[2]
		self.bPlane  = 1
		self.bOther  = 0
	end

	local planePV = self:block(self.bPlane):getBody().pv
	local otherPV = self:block(self.bOther):getBody().pv

	-- Outward normal of plane face in world, negated → toward other block.
	local planeNormalWorld = planePV.Rotation:VectorToWorldSpace(
		NormalIdHelpers.normalIdToVector3(self.planeID))
	local otherFaceLocal = otherPV.Rotation:VectorToObjectSpace(-planeNormalWorld)

	local bestDot, bestFace = -math.huge, 0
	for fid = 0, 5 do
		local fn = NormalIdHelpers.normalIdToVector3(fid)
		local d = otherFaceLocal:Dot(fn)
		if d > bestDot then bestDot = d; bestFace = fid end
	end
	self.otherPlaneID = bestFace

	local planeBlock = self:block(self.bPlane)
	local otherBlock = self:block(self.bOther)

	-- planeRect: half-extents of plane face. C++ uses vertex 0 directly
	-- (equivalent to half-extent vector because faces straddle origin).
	local pv0 = planeBlock:getFaceVertex(self.planeID, 0)
	local planeRect = planeBlock:getProjectedVertex(pv0, self.planeID)

	-- otherQuad: C++ transforms other-block face vertices into plane-local
	-- coords (otherToPlane.pointToWorldSpace), then projects them with
	-- otherBlock's own mapper — literal port including the C++ quirk.
	local otherToPlane = planePV:ToObjectSpace(otherPV)
	local otherQuad = {}
	for k = 0, 3 do
		local localV = otherBlock:getFaceVertex(self.otherPlaneID, k)
		local planeLocal = otherToPlane:PointToWorldSpace(localV)
		otherQuad[k + 1] = otherBlock:getProjectedVertex(planeLocal, self.planeID)
	end

	return self:intersectRectQuad(planeRect, otherQuad)
end

function BlockBlockContact:intersectRectQuad(planeRect: Vector2, otherQuad: table): number
	local pmin = Vector2.new(-planeRect.X, -planeRect.Y)
	local pmax = Vector2.new( planeRect.X,  planeRect.Y)

	-- quadCrossRect[edgeIdx 1..4][quadVert 1..4]
	-- edgeIdx: 1 = top (Y<=pmax.Y), 2 = right (X>=pmin.X),
	--          3 = bottom (Y>=pmin.Y), 4 = left (X<=pmax.X)
	local quadCrossRect = { {}, {}, {}, {} }
	local quadIn = { true, true, true, true }
	local found = 0

	for i = 1, 4 do
		local q = otherQuad[i]
		quadCrossRect[1][i] = (q.Y <= pmax.Y)
		quadCrossRect[2][i] = (q.X >= pmin.X)
		quadCrossRect[3][i] = (q.Y >= pmin.Y)
		quadCrossRect[4][i] = (q.X <= pmax.X)
		quadIn[i] = quadCrossRect[1][i] and quadCrossRect[2][i]
			and quadCrossRect[3][i] and quadCrossRect[4][i]
	end

	-- Pass 1: quad vertices inside the rect → POINT_PLANE(other → plane)
	for i = 1, 4 do
		if quadIn[i] then
			self:loadGeoPairPointPlane(self.bOther, self.bPlane,
				i - 1, self.otherPlaneID, self.planeID)
			found = found + 1
		end
	end

	if found == 4 then return found end

	-- Rect corners in CCW order (matching C++ rect[0..3]):
	--   rect[0] = ( pmax.X,  pmax.Y)
	--   rect[1] = ( pmin.X,  pmax.Y)
	--   rect[2] = ( pmin.X,  pmin.Y)
	--   rect[3] = ( pmax.X,  pmin.Y)
	local rect = {
		Vector2.new( pmax.X,  pmax.Y),
		Vector2.new( pmin.X,  pmax.Y),
		Vector2.new( pmin.X,  pmin.Y),
		Vector2.new( pmax.X,  pmin.Y),
	}

	-- rectCrossQuad[quadEdge 1..4][rectVert 1..4]
	local rectCrossQuad = { {}, {}, {}, {} }
	local rectIn = { true, true, true, true }

	for i = 1, 4 do
		local cur  = otherQuad[i]
		-- previous vertex (CCW): C++ (i+3)%4 in 0-based → here i-1 wrapped
		local prev = otherQuad[((i - 1 + 4 - 1) % 4) + 1]
		for j = 1, 4 do
			local m1 = rect[j] - cur
			local m2 = prev - cur
			local cross = (m2.X * m1.Y) - (m2.Y * m1.X)
			rectCrossQuad[i][j] = cross >= 0
			if not rectCrossQuad[i][j] then
				rectIn[j] = false
			end
		end
	end

	local wasZero = (found == 0)

	-- Pass 2: rect corners inside the quad → POINT_PLANE(plane → other)
	for j = 1, 4 do
		if rectIn[j] then
			self:loadGeoPairPointPlane(self.bPlane, self.bOther,
				j - 1, self.planeID, self.otherPlaneID)
			found = found + 1
		end
	end

	if wasZero and found == 4 then return found end

	-- Pass 3: edge-edge-plane for quad edges crossing the rect boundary.
	-- C++:
	--   for (i = 0..3)          // quad edge
	--     for (j = 3 downto 0)  // rect edge
	--       if quadCrossRect[i][j] != quadCrossRect[i][(j+3)%4]
	--       && rectCrossQuad[j][i] != rectCrossQuad[j][(i+1)%4]:
	--         loadGeoPairEdgeEdgePlane(
	--           bOther, bPlane,
	--           block(bOther)->faceVertexToEdge(otherPlaneID, (j+3)%4),
	--           block(bPlane) ->faceVertexToEdge(planeID, i));
	for i = 1, 4 do
		for j = 1, 4 do
			local prevJ1 = ((j - 1 + 4 - 1) % 4) + 1   -- j-1 wrapped in 1..4
			local nextI1 = (i % 4) + 1                 -- i+1 wrapped in 1..4

			if quadCrossRect[i][prevJ1] ~= quadCrossRect[i][j]
				and rectCrossQuad[j][i]  ~= rectCrossQuad[j][nextI1] then
				-- C++ (j_cpp+3)%4 with j_cpp = j-1  →  (j+2)%4 in 1-based
				local edgeQuadIdx  = (j + 2) % 4
				local edgePlaneIdx = (i - 1)

				local edgeQuad  = self:block(self.bOther):faceVertexToEdge(
					self.otherPlaneID, edgeQuadIdx)
				local edgePlane = self:block(self.bPlane):faceVertexToEdge(
					self.planeID, edgePlaneIdx)

				self:loadGeoPairEdgeEdgePlane(self.bOther, self.bPlane,
					edgeQuad, edgePlane)
				found = found + 1
			end
		end
	end

	return found
end

function BlockBlockContact:matchContactConnector(b0, b1, pairType: number, param0: number, param1: number)
	for i, c in ipairs(self.connectors) do
		if not self.matched[i] and c:match(b0, b1, pairType, param0, param1) then
			self.matched[i] = true
			Contact.contactPairMatches = Contact.contactPairMatches + 1
			return c
		end
	end
	Contact.contactPairMisses = Contact.contactPairMisses + 1
	local c = self:createConnector()
	table.insert(self.connectors, c)
	table.insert(self.matched, true)
	return c
end

function BlockBlockContact:deleteUnmatchedConnectors()
	for i = #self.connectors, 1, -1 do
		if not self.matched[i] then
			local c = self.connectors[i]
			table.remove(self.connectors, i)
			table.remove(self.matched, i)
			self:deleteConnector(c)
		end
	end
end

function BlockBlockContact:loadGeoPairPointPlane(pointBody: number, planeBody: number, pointID: number, pointFaceID: number, planeFaceID: number)
	local bPoint = self:block(pointBody):getBody()
	local bPlane = self:block(planeBody):getBody()
	local pointPos = self:block(pointBody):getFaceVertex(pointFaceID, pointID)
	local planePos = self:block(planeBody):getFaceVertex(planeFaceID, 0)
	local c = self:matchContactConnector(bPoint, bPlane, GeoPairType.POINT_PLANE_PAIR, pointID, planeFaceID)
	c:setPointPlane(bPoint, bPlane, pointPos, planePos, pointID, planeFaceID)
end

function BlockBlockContact:loadGeoPairEdgeEdge(b0: number, b1: number, edge0: number, edge1: number)
	local block0 = self:block(b0)
	local block1 = self:block(b1)
	local body0 = block0:getBody()
	local body1 = block1:getBody()
	local v0a, _ = block0:getEdgeVertex(edge0)
	local v1a, _ = block1:getEdgeVertex(edge1)
	local n0 = block0:getEdgeNormal(edge0)
	local n1 = block1:getEdgeNormal(edge1)
	local c = self:matchContactConnector(body0, body1, GeoPairType.EDGE_EDGE_PAIR, n0, n1)
	c:setEdgeEdge(body0, body1, v0a, v1a, n0, n1)
end

function BlockBlockContact:loadGeoPairEdgeEdgePlane(edgeBody: number, planeBody: number, edge0: number, edge1: number)
	local blockE = self:block(edgeBody)
	local blockP = self:block(planeBody)
	local bodyE  = blockE:getBody()
	local bodyP  = blockP:getBody()

	local n0 = blockE:getEdgeNormal(edge0)
	local n1 = blockP:getEdgeNormal(edge1)

	local c = self:matchContactConnector(bodyE, bodyP,
		GeoPairType.EDGE_EDGE_PLANE_PAIR, n0, n1)

	local vE, _ = blockE:getEdgeVertex(edge0)
	local vP, _ = blockP:getEdgeVertex(edge1)

	-- C++: gridSize[edgeNormal0 % 3] — NOT planeID % 3.
	local gridSize = blockE:getGridSize()
	local idx = n0 % 3
	local gridComponent
	if idx == 0 then gridComponent = gridSize.X
	elseif idx == 1 then gridComponent = gridSize.Y
	else gridComponent = gridSize.Z end

	c:setEdgeEdgePlane(bodyE, bodyP, vE, vP, n0, n1, self.planeID, gridComponent)
end

function BlockBlockContact:stepContact(): boolean
	if not self:computeIsColliding(0) then
		self:deleteAllConnectors()
		self.feature = { -1, -1 }
		return false
	end

	local planeContact, ok = self:getBestPlaneEdge(0)
	if not ok then
		self:deleteAllConnectors()
		return false
	end

	if self:inKernel() then
		self.matched = {}
		for i = 1, #self.connectors do
			self.matched[i] = false
		end

		if planeContact then
			self:computePlaneContact()
		else
			self:loadGeoPairEdgeEdge(0, 1, self.feature[1] - 6, self.feature[2] - 6)
		end
		self:deleteUnmatchedConnectors()
	end
	return true
end

function BlockBlockContact:deleteAllConnectors()
	for _, c in ipairs(self.connectors) do
		self:deleteConnector(c)
	end
	self.connectors = {}
	self.matched = {}
end





--local BlockBlockContact = setmetatable({}, { __index = Contact })
--BlockBlockContact.__index = BlockBlockContact

--function BlockBlockContact.new(p0, p1)
--	local self = setmetatable(Contact.new(p0, p1), BlockBlockContact)
--	self.connectors = {}
--	self.matched = {}
--	self.separatingAxisId = 0
--	self.separatingBodyId = 0
--	self.feature = { -1, -1 }
--	self.bPlane = 0
--	self.bOther = 0
--	self.planeID = 0
--	self.otherPlaneID = 0
--	return self
--end

--function BlockBlockContact:block(i: number) return self:getPrimitive(i) end

--function BlockBlockContact:computeIsColliding(_overlapIgnored: number): boolean
--	return Primitive.aaBoxCollide(self:block(0), self:block(1))
--end

---- SAT: find the deepest penetration axis.
---- Returns (planeContact: boolean, ok: boolean)
----function BlockBlockContact:getBestPlaneEdge(overlapIgnored: number): (boolean, boolean)
----	local bestPlaneLength = math.huge
----	local bestEdgeLength = math.huge
----	local bestFeature = { -1, -1 }
----	local planeContact = false
----	local foundSeparating = false

----	local half0 = self:block(0):getGridSize() * 0.5
----	local half1 = self:block(1):getGridSize() * 0.5
----	local prim0PV = self:block(0):getBody().pv
----	local prim1PV = self:block(1):getBody().pv
----	local delta = prim1PV.Position - prim0PV.Position

----	-- Face axes of both blocks
----	local faceAxes = {
----		{ body = 0, axis = 0, dir = prim0PV.Rotation.RightVector },
----		{ body = 0, axis = 1, dir = prim0PV.Rotation.UpVector },
----		{ body = 0, axis = 2, dir = -prim0PV.Rotation.LookVector },
----		{ body = 1, axis = 0, dir = prim1PV.Rotation.RightVector },
----		{ body = 1, axis = 1, dir = prim1PV.Rotation.UpVector },
----		{ body = 1, axis = 2, dir = -prim1PV.Rotation.LookVector },
----	}

----	for _, fa in ipairs(faceAxes) do
----		local axis = fa.dir
----		local proj0 = math.abs(prim0PV.Rotation.RightVector:Dot(axis)) * half0.X
----			+ math.abs(prim0PV.Rotation.UpVector:Dot(axis)) * half0.Y
----			+ math.abs(-prim0PV.Rotation.LookVector:Dot(axis)) * half0.Z
----		local proj1 = math.abs(prim1PV.Rotation.RightVector:Dot(axis)) * half1.X
----			+ math.abs(prim1PV.Rotation.UpVector:Dot(axis)) * half1.Y
----			+ math.abs(-prim1PV.Rotation.LookVector:Dot(axis)) * half1.Z
----		local dist = math.abs(delta:Dot(axis))
----		local overlap = proj0 + proj1 - dist

----		if overlap <= overlapIgnored then
----			-- Separating axis found: not colliding
----			return false, false
----		end

----		if fa.body == 0 then
----			if overlap < bestPlaneLength then
----				bestPlaneLength = overlap
----				bestFeature[1] = (delta:Dot(axis) > 0) and fa.axis or fa.axis + 3
----				bestFeature[2] = -1
----				planeContact = true
----				foundSeparating = false
----			end
----		else
----			if overlap < bestPlaneLength then
----				bestPlaneLength = overlap
----				bestFeature[2] = (delta:Dot(axis) > 0) and fa.axis + 3 or fa.axis
----				bestFeature[1] = -1
----				planeContact = true
----				foundSeparating = false
----			end
----		end
----	end

----	-- Edge-edge cross-product axes (9)
----	for i = 0, 2 do
----		local a0 = i == 0 and prim0PV.Rotation.RightVector or i == 1 and prim0PV.Rotation.UpVector or -prim0PV.Rotation.LookVector
----		for j = 0, 2 do
----			local a1 = j == 0 and prim1PV.Rotation.RightVector or j == 1 and prim1PV.Rotation.UpVector or -prim1PV.Rotation.LookVector
----			local cross = a0:Cross(a1)
----			if cross.Magnitude > 0.001 then
----				cross = cross.Unit
----				local proj0 = math.abs(prim0PV.Rotation.RightVector:Dot(cross)) * half0.X
----					+ math.abs(prim0PV.Rotation.UpVector:Dot(cross)) * half0.Y
----					+ math.abs(-prim0PV.Rotation.LookVector:Dot(cross)) * half0.Z
----				local proj1 = math.abs(prim1PV.Rotation.RightVector:Dot(cross)) * half1.X
----					+ math.abs(prim1PV.Rotation.UpVector:Dot(cross)) * half1.Y
----					+ math.abs(-prim1PV.Rotation.LookVector:Dot(cross)) * half1.Z
----				local dist = math.abs(delta:Dot(cross))
----				local overlap = proj0 + proj1 - dist
----				if overlap <= overlapIgnored then
----					return false, false
----				end
----				if overlap < bestEdgeLength then
----					bestEdgeLength = overlap
----					if overlap * 10 < bestPlaneLength then
----						bestFeature[1] = self:block(0):getClosestEdge(prim0PV.Rotation, i, cross) + 6
----						bestFeature[2] = self:block(1):getClosestEdge(prim1PV.Rotation, j, -cross) + 6
----						planeContact = false
----					end
----				end
----			end
----		end
----	end

----	self.feature[1] = bestFeature[1]
----	self.feature[2] = bestFeature[2]
----	return planeContact, true
----end


---- SAT: find the deepest penetration axis.
---- Returns (planeContact: boolean, ok: boolean)
--function BlockBlockContact:getBestPlaneEdge(overlapIgnored: number): (boolean, boolean)
--	local bestPlaneLength = math.huge
--	local bestEdgeLength  = math.huge
--	local bestFeature     = { -1, -1 }
--	local planeContact    = false

--	local lastFeature = { self.feature[1], self.feature[2] }
--	local checkLastFeature = (lastFeature[1] >= 0 and lastFeature[1] < 6)
--		or (lastFeature[2] >= 0 and lastFeature[2] < 6)
--	local lastPlaneLength = math.huge

--	local half0 = self:block(0):getGridSize() * 0.5
--	local half1 = self:block(1):getGridSize() * 0.5
--	local prim0PV = self:block(0):getBody().pv
--	local prim1PV = self:block(1):getBody().pv

--	local axes0 = {
--		{ id = 0, dir = prim0PV.Rotation.RightVector,   half = half0.X },
--		{ id = 1, dir = prim0PV.Rotation.UpVector,      half = half0.Y },
--		{ id = 2, dir = -prim0PV.Rotation.LookVector,   half = half0.Z },
--	}
--	local axes1 = {
--		{ id = 0, dir = prim1PV.Rotation.RightVector,   half = half1.X },
--		{ id = 1, dir = prim1PV.Rotation.UpVector,      half = half1.Y },
--		{ id = 2, dir = -prim1PV.Rotation.LookVector,   half = half1.Z },
--	}

--	local r0 = prim0PV.Rotation
--	local r1 = prim1PV.Rotation
--	local ax0 = { r0.RightVector, r0.UpVector, -r0.LookVector }
--	local ax1 = { r1.RightVector, r1.UpVector, -r1.LookVector }
--	local half0v = { half0.X, half0.Y, half0.Z }
--	local half1v = { half1.X, half1.Y, half1.Z }

--	local function projectHalf(rotAxes, halfV, axis)
--		return math.abs(rotAxes[1]:Dot(axis)) * halfV[1]
--			+ math.abs(rotAxes[2]:Dot(axis)) * halfV[2]
--			+ math.abs(rotAxes[3]:Dot(axis)) * halfV[3]
--	end

--	-- ── Face axes (6): per-body delta sign, with hysteresis ────────────
--	for baseId = 0, 1 do
--		local testId  = 1 - baseId
--		local basePV  = (baseId == 0) and prim0PV or prim1PV
--		local testPV  = (baseId == 0) and prim1PV or prim0PV
--		local delta   = testPV.Position - basePV.Position   -- points base→test
--		local axes    = (baseId == 0) and axes0 or axes1

--		for _, fa in ipairs(axes) do
--			local axis = fa.dir
--			local proj0 = projectHalf(ax0, half0v, axis)
--			local proj1 = projectHalf(ax1, half1v, axis)
--			local dist  = math.abs(delta:Dot(axis))
--			local overlap = proj0 + proj1 - dist

--			if overlap <= overlapIgnored then
--				return false, false    -- separating axis
--			end

--			if overlap < bestPlaneLength then
--				bestPlaneLength = overlap
--				local sign = delta:Dot(axis) > 0
--				bestFeature[baseId + 1] = sign and fa.id or (fa.id + 3)
--				bestFeature[testId + 1] = -1
--				planeContact = true

--				if checkLastFeature and (lastFeature[baseId + 1] % 3 == fa.id) then
--					lastPlaneLength = overlap
--				end
--			end
--		end
--	end

--	-- ── Hysteresis: keep previous plane unless new one is >1% better ──
--	if checkLastFeature then
--		if bestFeature[1] ~= lastFeature[1] or bestFeature[2] ~= lastFeature[2] then
--			if not (bestPlaneLength * 1.01 < lastPlaneLength) then
--				bestPlaneLength = lastPlaneLength
--				bestFeature[1]  = lastFeature[1]
--				bestFeature[2]  = lastFeature[2]
--			end
--		end
--	end

--	-- ── Edge-edge cross axes (9) ───────────────────────────────────────
--	local p0p1 = prim1PV.Position - prim0PV.Position

--	for i = 0, 2 do
--		local a0 = ax0[i + 1]
--		for j = 0, 2 do
--			local a1 = ax1[j + 1]
--			local cross = a0:Cross(a1)
--			if cross.Magnitude > 0.001 then
--				cross = cross.Unit
--				local proj0 = projectHalf(ax0, half0v, cross)
--				local proj1 = projectHalf(ax1, half1v, cross)
--				local dist  = math.abs(p0p1:Dot(cross))
--				local overlap = proj0 + proj1 - dist

--				if overlap <= overlapIgnored then
--					return false, false
--				end

--				if overlap < bestEdgeLength then
--					bestEdgeLength = overlap
--					if overlap * 10 < bestPlaneLength then
--						if p0p1:Dot(cross) > 0 then
--							bestFeature[1] = self:block(0):getClosestEdge(prim0PV.Rotation, i, cross) + 6
--							bestFeature[2] = self:block(1):getClosestEdge(prim1PV.Rotation, j, -cross) + 6
--						else
--							bestFeature[1] = self:block(0):getClosestEdge(prim0PV.Rotation, i, -cross) + 6
--							bestFeature[2] = self:block(1):getClosestEdge(prim1PV.Rotation, j, cross) + 6
--						end
--						planeContact = false
--					end
--				end
--			end
--		end
--	end

--	self.feature[1] = bestFeature[1]
--	self.feature[2] = bestFeature[2]
--	return planeContact, true
--end

--function BlockBlockContact:computePlaneContact(): number
--	if self.feature[1] >= 0 and self.feature[1] < 6 then
--		self.planeID = self.feature[1]
--		self.bPlane = 0
--		self.bOther = 1
--	else
--		self.planeID = self.feature[2]
--		self.bPlane = 1
--		self.bOther = 0
--	end

--	-- Find the "other" face that's opposite to the plane
--	local planePV = self:block(self.bPlane):getBody().pv
--	local otherPV = self:block(self.bOther):getBody().pv
--	local planeNormalWorld = planePV.Rotation:VectorToWorldSpace(NormalIdHelpers.normalIdToVector3(self.planeID))
--	local otherFaceLocal = otherPV.Rotation:VectorToObjectSpace(-planeNormalWorld)

--	local bestDot = -math.huge
--	local bestFace = 0
--	for fid = 0, 5 do
--		local fn = NormalIdHelpers.normalIdToVector3(fid)
--		local d = otherFaceLocal:Dot(fn)
--		if d > bestDot then bestDot = d; bestFace = fid end
--	end
--	self.otherPlaneID = bestFace

--	-- Project the plane's face into its own 2D, compute its half-extent
--	local pminX, pminY = math.huge, math.huge
--	local pmaxX, pmaxY = -math.huge, -math.huge
--	for k = 0, 3 do
--		local v = self:block(self.bPlane):getFaceVertex(self.planeID, k)
--		local p = self:block(self.bPlane):getProjectedVertex(v, self.planeID)
--		pminX = math.min(pminX, p.X); pmaxX = math.max(pmaxX, p.X)
--		pminY = math.min(pminY, p.Y); pmaxY = math.max(pmaxY, p.Y)
--	end
--	local planeRectHalf = Vector2.new((pmaxX - pminX) * 0.5, (pmaxY - pminY) * 0.5)

--	-- Project the "other" face into the plane's local 2D
--	local otherQuad = {}
--	local otherToPlane = planePV:ToObjectSpace(otherPV)
--	for k = 0, 3 do
--		local worldV = otherToPlane:PointToWorldSpace(self:block(self.bOther):getFaceVertex(self.otherPlaneID, k))
--		otherQuad[k + 1] = self:block(self.bOther):getProjectedVertex(
--			planePV:PointToObjectSpace(worldV), self.planeID)
--	end

--	return self:intersectRectQuad(planeRectHalf, otherQuad)
--end

--function BlockBlockContact:intersectRectQuad(planeRectHalf: Vector2, otherQuad: table): number
--	local pmin = Vector2.new(-planeRectHalf.X, -planeRectHalf.Y)
--	local pmax = Vector2.new(planeRectHalf.X, planeRectHalf.Y)
--	local found = 0
--	local centroidX, centroidY = 0, 0

--	for i = 1, 4 do
--		local q = otherQuad[i]
--		centroidX = centroidX + q.X * 0.25
--		centroidY = centroidY + q.Y * 0.25
--	end

--	-- Emit POINT_PLANE connectors for each quad vertex inside the rect
--	for i = 1, 4 do
--		local q = otherQuad[i]
--		if q.X >= pmin.X and q.X <= pmax.X and q.Y >= pmin.Y and q.Y <= pmax.Y then
--			self:loadGeoPairPointPlane(self.bOther, self.bPlane, i - 1, self.otherPlaneID, self.planeID)
--			found = found + 1
--		end
--	end

--	-- If no corners inside, check if centroid is inside the rect
--	if found == 0 then
--		if centroidX >= pmin.X and centroidX <= pmax.X and centroidY >= pmin.Y and centroidY <= pmax.Y then
--			self:loadGeoPairPointPlane(self.bOther, self.bPlane, 0, self.otherPlaneID, self.planeID)
--			found = 1
--		end
--	end

--	return found
--end

--function BlockBlockContact:matchContactConnector(b0, b1, pairType: number, param0: number, param1: number)
--	for i, c in ipairs(self.connectors) do
--		if not self.matched[i] and c:match(b0, b1, pairType, param0, param1) then
--			self.matched[i] = true
--			Contact.contactPairMatches = Contact.contactPairMatches + 1
--			return c
--		end
--	end
--	Contact.contactPairMisses = Contact.contactPairMisses + 1
--	local c = self:createConnector()
--	table.insert(self.connectors, c)
--	table.insert(self.matched, true)
--	return c
--end

--function BlockBlockContact:deleteUnmatchedConnectors()
--	for i = #self.connectors, 1, -1 do
--		if not self.matched[i] then
--			local c = self.connectors[i]
--			table.remove(self.connectors, i)
--			table.remove(self.matched, i)
--			self:deleteConnector(c)
--		end
--	end
--end

--function BlockBlockContact:loadGeoPairPointPlane(pointBody: number, planeBody: number, pointID: number, pointFaceID: number, planeFaceID: number)
--	local bPoint = self:block(pointBody):getBody()
--	local bPlane = self:block(planeBody):getBody()
--	local pointPos = self:block(pointBody):getFaceVertex(pointFaceID, pointID)
--	local planePos = self:block(planeBody):getFaceVertex(planeFaceID, 0)
--	local c = self:matchContactConnector(bPoint, bPlane, GeoPairType.POINT_PLANE_PAIR, pointID, planeFaceID)
--	c:setPointPlane(bPoint, bPlane, pointPos, planePos, pointID, planeFaceID)
--end

--function BlockBlockContact:loadGeoPairEdgeEdge(b0: number, b1: number, edge0: number, edge1: number)
--	local block0 = self:block(b0)
--	local block1 = self:block(b1)
--	local body0 = block0:getBody()
--	local body1 = block1:getBody()
--	local v0a, _ = block0:getEdgeVertex(edge0)
--	local v1a, _ = block1:getEdgeVertex(edge1)
--	local n0 = block0:getEdgeNormal(edge0)
--	local n1 = block1:getEdgeNormal(edge1)
--	local c = self:matchContactConnector(body0, body1, GeoPairType.EDGE_EDGE_PAIR, n0, n1)
--	c:setEdgeEdge(body0, body1, v0a, v1a, n0, n1)
--end

--function BlockBlockContact:stepContact(): boolean
--	if not self:computeIsColliding(0) then
--		self:deleteAllConnectors()
--		self.feature = { -1, -1 }
--		return false
--	end

--	local planeContact, ok = self:getBestPlaneEdge(0)
--	if not ok then
--		self:deleteAllConnectors()
--		return false
--	end

--	if self:inKernel() then
--		self.matched = {}
--		for i = 1, #self.connectors do
--			self.matched[i] = false
--		end

--		if planeContact then
--			self:computePlaneContact()
--		else
--			self:loadGeoPairEdgeEdge(0, 1, self.feature[1] - 6, self.feature[2] - 6)
--		end
--		self:deleteUnmatchedConnectors()
--	end
--	return true
--end

--function BlockBlockContact:deleteAllConnectors()
--	for _, c in ipairs(self.connectors) do
--		self:deleteConnector(c)
--	end
--	self.connectors = {}
--	self.matched = {}
--end

-- ── Exports ────────────────────────────────────────────────────────────
Contact.BallBallContact   = BallBallContact
Contact.BallBlockContact  = BallBlockContact
Contact.BlockBlockContact = BlockBlockContact

return Contact