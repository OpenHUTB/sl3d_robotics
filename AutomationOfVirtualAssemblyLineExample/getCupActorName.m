function [cupActorName, rot] = getCupActorName(cupID)
%getCupActorName get actor name from ID

% Copyright 2024 The MathWorks, Inc.

cupActorName = zeros(1,1,'uint8');
rot = zeros(1,3,'single');

W = sim3d.World.getWorld(bdroot);
if ~isempty(W) && cupID > 0
    P1 = W.UserData.PlasticCups{cupID};
    P=P1.Parent.Parent.Parent;
    cupActorName = uint8(P.Name)';
    rot = P.Rotation;
end

end