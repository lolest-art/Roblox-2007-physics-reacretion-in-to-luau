
-- EdgeList.lua
-- Port of the EdgeList struct from v8world/Primitive.h, whose static
-- insert/remove functions were defined in Primitive.cpp.
--
-- Each Primitive has TWO EdgeLists: `joints` and `contacts`. Every Edge
-- appears in exactly one or both of its two primitive's lists — one
-- entry per primitive, tracked by `next0` (for prim0's list) and
-- `next1` (for prim1's list). This is why "insertEdge" is called twice
-- during Primitive::insertEdge (once per primitive).
--
-- The list is a plain singly-linked list with `first` pointing to the
-- head, and `num` a counter. No head/tail — insert always prepends.

local EdgeList = {}
EdgeList.__index = EdgeList

function EdgeList.new()
	return setmetatable({ first = nil, num = 0 }, EdgeList)
end

-- Insert `e` at the head of the list. `p` selects which of e's
-- next0/next1 slots to use (e:getNext(p) is the "current head" link for p).
function EdgeList.insertEdge(p, e, list)
	e:setNext(p, list.first)
	list.first = e
	list.num = list.num + 1
end

function EdgeList.removeEdge(p, e, list)
	local current = list.first
	if current == e then
		list.first = e:getNext(p)
	else
		while current:getNext(p) ~= e do
			current = current:getNext(p)
		end
		current:setNext(p, e:getNext(p))
	end
	list.num = list.num - 1
end

function EdgeList:hasEdge(): boolean
	return self.first ~= nil
end

return EdgeList