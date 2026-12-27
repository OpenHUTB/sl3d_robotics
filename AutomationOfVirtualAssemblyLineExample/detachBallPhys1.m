function detachBallPhys1(ShuttleID)
try
    variantState = get_param([bdroot,'/Variant State'],'Value');
catch
    variantState = '0';

if strcmp(variantState,'0')
    % Activate for Simulation 3D Actor block
    W = sim3d.World.getWorld(bdroot);
    if ~isempty(W)
        % Ball
        P=W.UserData.HoldedActor2;

        % Change the parent (better API in future)
        P.attachTo([]);

        % Set the Ball properties
        % P.propagate('Friction',true);
        P.Collisions = true;
        P.Physics = true;
        P.Gravity = true;


        % falling
        W.UserData.HoldedActor2 = P;
    end

end

end