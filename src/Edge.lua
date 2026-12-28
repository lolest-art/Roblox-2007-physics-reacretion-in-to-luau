--!strict
-- Edge.lua
-- Port of v8world/Edge.h + v8world/Edge.cpp.
-- Edges are either JOINT or CONTACT. Each edge participates in TWO
-- per-primitive linked lists (one for prim0, one for prim1) — that's
-- why there are two `next` slots (next0, next1).
--
-- Note: in the C++, Edge inherits from IPipelined which tracks the
-- current pipeline stage. We haven't ported IPipelined yet, so we
-- store the kernel directly on the edge.

local Edge = {}
Edge.__index = Edge

Edge.EdgeType = {
	JOINT   = 0,
	CONTACT = 1,
}

Edge.EdgeState = {
	UNDEFINED         = 0,
	STEPPING          = 1,
	SLEEPING          = 2,
	TOUCHING          = 3,
	TOUCHING_SLEEPING = 4,
}

function Edge.new(prim0, prim1)
	return setmetatable({
		prim0       = prim0,
		prim1       = prim1,
		edgeState   = Edge.EdgeState.UNDEFINED,
		next0       = nil,
		next1       = nil,
		inEdgeList  = false,
		_kernel     = nil,
	}, Edge)
end

-- Subclass responsibility: return Edge.EdgeType.JOINT or .CONTACT.
function Edge:getEdgeType(): number
	error("Edge:getEdgeType is abstract")
end

function Edge:getInEdgeList(): boolean return self.inEdgeList end
function Edge:setInEdgeList(v: boolean) self.inEdgeList = v end

function Edge:getEdgeState(): number return self.edgeState end
function Edge:setEdgeState(s: number) self.edgeState = s end

function Edge:getPrimitive(i: number)
	if i == 0 then return self.prim0 else return self.prim1 end
end

function Edge:otherPrimitive(p)
	if p == self.prim0 then return self.prim1 else return self.prim0 end
end

function Edge:getPrimitiveId(p) : number
	if p == self.prim0 then return 0
	elseif p == self.prim1 then return 1
	else return -1 end
end

function Edge:getNext(p)
	if p == self.prim0 then return self.next0 else return self.next1 end
end

function Edge:setNext(p, e)
	if p == self.prim0 then self.next0 = e
	else self.next1 = e end
end

function Edge:links(p0, p1): boolean
	return (self.prim0 == p0 and self.prim1 == p1)
		or (self.prim0 == p1 and self.prim1 == p0)
end

function Edge:linksOne(p): boolean
	return p == self.prim0 or p == self.prim1
end

-- Default: just reassign the slot. `Joint` overrides this with
-- world notification hooks.
function Edge:setPrimitive(i: number, p)
	if i == 0 then self.prim0 = p
	else self.prim1 = p end
end

-- ── Kernel pipeline (stubbed since IPipelined isn't ported yet) ────────
function Edge:putInKernel(kernel)
	self._kernel = kernel
end

function Edge:removeFromKernel()
	self._kernel = nil
end

function Edge:getKernel()
	return self._kernel
end

function Edge:inKernel()
	return self._kernel ~= nil
end

function Edge:getWorld()
	return nil
end

return Edge