function item = rdk_item(RDK, name, itemType)
% RDK_ITEM  Look up a RoboDK item by its exact name.
%   item = rdk_item(RDK, name, itemType)
%   Inputs:
%     RDK       Robolink object
%     name      item name (char)
%     itemType  RoboDK item type, e.g. RDK.ITEM_TYPE_ROBOT
%   Output:
%     item      RobolinkItem
%   RDK.Item returns the closest match when no item has the exact name; this
%   function raises an error instead.
item = RDK.Item(name, itemType);
if ~item.Valid() || ~strcmp(item.Name(), name)
    error('rdk_item:notFound', 'RoboDK item "%s" not found in the open station.', name);
end
end
