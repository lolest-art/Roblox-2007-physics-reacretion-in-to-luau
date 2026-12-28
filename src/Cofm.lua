-- Cofm.lua
-- Port of v8kernel/Cofm.h + Cofm.cpp
-- Caches the center-of-mass position, total mass, and moment of a body tree.

local Math = require(script.Parent.Parent.util.Math)
local Matrix3 = require(script.Parent.Parent.G3D.Matrix3)
type Matrix3Impl = {
	c0: Vector3,
	c1: Vector3,
	c2: Vector3,
}

local Cofm = {}
Cofm.__index = Cofm

function Cofm.new(body)
	return setmetatable({
		body = body,
		dirty = true,
		cofmInBody = Vector3.zero,
		mass = 0,
		moment = nil,  -- Matrix3 or nil
	}, Cofm)
end

function Cofm:getIsDirty(): boolean return self.dirty end
function Cofm:makeDirty() self.dirty = true end

function Cofm:updateIfDirty()
	if not self.dirty then return end

	local body = self.body
	self.mass = body:getMass()
	local point = body:getPV().Position * self.mass

	for i = 0, body:numChildren() - 1 do
		local child = body:getChild(i)
		local childMass = child:getBranchMass()
		self.mass = self.mass + childMass
		point = point + child:getBranchCofmPos() * childMass
	end
	point = point / self.mass

	local bodyPV = body:getPV()
	self.cofmInBody = bodyPV.Rotation:VectorToObjectSpace(point - bodyPV.Position)

	local IWorld = body:getIWorldAtPoint(point)
	for i = 0, body:numChildren() - 1 do
		local child = body:getChild(i)
		IWorld = Matrix3.add(IWorld, child:getBranchIWorldAtPoint(point))
	end
	self.moment = Matrix3.mul(Matrix3.transpose(Matrix3.fromCFrame(bodyPV.Rotation)),
		Matrix3.mul(IWorld, Matrix3.fromCFrame(bodyPV.Rotation)))

	self.dirty = false
end

function Cofm:getMass(): number
	self:updateIfDirty()
	return self.mass
end

function Cofm:getMoment()
	self:updateIfDirty()
	return self.moment
end

function Cofm:getCofmInBody(): Vector3
	self:updateIfDirty()
	return self.cofmInBody
end

--function Body:getIWorldAtPoint(point)
--	self:updatePV()
--	local iBody = self:getIBody()
--	local rot = Matrix3.fromCFrame(self.pv.Rotation)
--	local iWorldAtCofm = Matrix3.mul(Matrix3.mul(rot, iBody), Matrix3.transpose(rot))
--	return Math.getIWorldAtPoint(self.pv.Position, point, iWorldAtCofm, self.mass)
--end

return Cofm