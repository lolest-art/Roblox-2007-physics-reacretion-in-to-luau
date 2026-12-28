-- Anchor.lua
-- Port of v8world/Anchor.h
-- A thin marker object: existence == "this primitive is anchored".
-- Owned by Primitive (_anchorObject) and, once clumped, by Clump (anchor).

local Anchor = {}
Anchor.__index = Anchor

function Anchor.new(primitive)
	assert(primitive, "Anchor needs a primitive")
	return setmetatable({
		primitive = primitive,
	}, Anchor)
end

function Anchor:getPrimitive() return self.primitive end
function Anchor:setPrimitive(p) self.primitive = p end
function Anchor:isAnchor() return true end

return Anchor