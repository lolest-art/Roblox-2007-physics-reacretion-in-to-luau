
-- SimBody.lua
-- Port of v8kernel/SimBody.h + SimBody.cpp
-- The single-substep integrator. Called once per kernel step (4560 Hz).

local Math       = require(script.Parent.Parent.util.Math)
local Matrix3    = require(script.Parent.Parent.G3D.Matrix3)
local Quaternion = require(script.Parent.Parent.G3D.Quaternion)
local Constants  = require(script.Parent.Constants)

local SimBody = {}
SimBody.__index = SimBody

function SimBody.new(body)
	return setmetatable({
		body = body,
		dirty = true,
		pv = CFrame.new(),
		_velocityLinear = Vector3.zero,
		_velocityAngular = Vector3.zero,
		qOrientation = Quaternion.identity(),
		angMomentum = Vector3.zero,
		momentRecip = Vector3.one,
		massRecip = 0,
		constantForceY = 0,
		force = Vector3.zero,
		torque = Vector3.zero,
	}, SimBody)
end

function SimBody:makeDirty() self.dirty = true end
function SimBody:getDirty(): boolean return self.dirty end

function SimBody:updateIfDirty()
	if self.dirty then
		self:update()
	end
end

function SimBody:update()
	local body = self.body
	local cofmOffset = body:getCofmOffset()
	-- Position offset by cofm
	self.pv = CFrame.new(body.pv.Position + body.pv.Rotation:VectorToWorldSpace(cofmOffset)) * body.pv.Rotation
	self._velocityLinear = body._velocityLinear
	self._velocityAngular = body._velocityAngular

	-- Normalize orientation quaternion
	self.qOrientation = Quaternion.fromMatrix3(Matrix3.fromCFrame(self.pv.Rotation))
	local m = self.qOrientation:magnitude()
	if m > 0 then
		self.qOrientation = Quaternion.new(
			self.qOrientation.w / m,
			self.qOrientation.x / m,
			self.qOrientation.y / m,
			self.qOrientation.z / m
		)
	end

	-- Angular momentum = I_world * angular_velocity
	self.angMomentum = Matrix3.mulVec(body:getBranchIWorld(), self._velocityAngular)

	-- Reciprocals
	local mass = body:getBranchMass()
	self.massRecip = (mass > 0) and (1 / mass) or 0

	local iBody = body:getBranchIBody()
	-- momentRecip = 1 / diag(iBody)
	self.momentRecip = Vector3.new(
		(iBody:get(0, 0) > 0) and (1 / iBody:get(0, 0)) or 0,
		(iBody:get(1, 1) > 0) and (1 / iBody:get(1, 1)) or 0,
		(iBody:get(2, 2) > 0) and (1 / iBody:get(2, 2)) or 0
	)

	-- Gravity
	self.constantForceY = mass * 20 * Constants.getKmsGravity().Y

	self.dirty = false
end

function SimBody:accumulateForceCofm(f: Vector3)
	self:updateIfDirty()
	self.force = self.force + f
end

function SimBody:accumulateForce(f: Vector3, worldPos: Vector3)
	self:updateIfDirty()
	self.force = self.force + f
	-- torque += (worldPos - pv.translation) × force
	self.torque = self.torque + (worldPos - self.pv.Position):Cross(f)
end

function SimBody:accumulateTorque(t: Vector3)
	self:updateIfDirty()
	self.torque = self.torque + t
end

function SimBody:resetAccumulators()
	self:updateIfDirty()
	self.force = Vector3.new(0, self.constantForceY, 0)
	self.torque = Vector3.zero
end

-- Port of SimBody::step(dt)
function SimBody:step(dt: number)
	self:updateIfDirty()

	local damping = 0.9998  -- from C++: "someConstant = 0.99980003f"
	-- angMomentum = torque * dt + angMomentum * damping
	self.angMomentum = self.torque * dt + self.angMomentum * damping

	-- angular velocity = I_world_inv * angMomentum
	self._velocityAngular = self:computeAngularVelocity()

	-- Integrate orientation via quaternion
	--   q_delta = 0.5 * dt * (omega_quat * q)
	local omegaQuat = Quaternion.new(0, self._velocityAngular.X, self._velocityAngular.Y, self._velocityAngular.Z)
	local qDelta = omegaQuat * self.qOrientation * (0.5 * dt)
	self.qOrientation = self.qOrientation + qDelta
	local mag = self.qOrientation:magnitude()
	if mag > 0 then
		self.qOrientation = Quaternion.new(
			self.qOrientation.w / mag,
			self.qOrientation.x / mag,
			self.qOrientation.y / mag,
			self.qOrientation.z / mag
		)
	end

	-- Update CFrame from quaternion (rotation only; preserve position)
	self.pv = CFrame.new(self.pv.Position) * self.qOrientation:toCFrame()

	-- Linear integration
	self._velocityLinear = self._velocityLinear + self.force * self.massRecip * dt
	self.pv = self.pv + self._velocityLinear * dt

	-- Reset forces
	self.force = Vector3.new(0, self.constantForceY, 0)
	self.torque = Vector3.zero

	-- Optional denorm fix (C++ does this)
	-- Skip for now; Luau doesn't have denormal numbers.
end

-- Matrix3-based inverse: I_world_inv = R * diag(momentRecip) * R^T
function SimBody:computeAngularVelocity(): Vector3
	local rot = Matrix3.fromCFrame(self.pv.Rotation)
	local diagRecip = Matrix3.fromDiagonal(self.momentRecip)
	local temp = Matrix3.mul(rot, diagRecip)
	local iWorldInv = Matrix3.mul(temp, Matrix3.transpose(rot))
	return iWorldInv:mulVec(self.angMomentum)
end

-- The C++'s getOwnerPV: returns PV at the owner's frame (offset by -cofm)
function SimBody:getOwnerPV(): (CFrame, Vector3, Vector3)
	local cofmOffset = self.body:getCofmOffset()
	local worldPos = self.pv.Position - self.pv.Rotation:VectorToWorldSpace(cofmOffset)
	return CFrame.new(worldPos) * self.pv.Rotation, self._velocityLinear, self._velocityAngular
end

return SimBody