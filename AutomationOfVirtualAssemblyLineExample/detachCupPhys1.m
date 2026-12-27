function detachCupPhys1(ShuttleID)
try
    variantState = get_param([bdroot,'/Variant State'],'Value');
catch
    variantState = '0';
    

if strcmp(variantState,'0')
    % Activate for Simulation 3D Actor block
    W = sim3d.World.getWorld(bdroot);
    if ~isempty(W) && ~isempty(W.UserData.HoldedActor)
        if isempty(W.UserData.HoldedActorCup2)
            P = W.UserData.HoldedActorCup1;
        else
            P = W.UserData.HoldedActorCup2;
        end

        % Change the parent (better API in future)
        P.attachTo([]);

        % Set the Cup properties
        W.UserData.HoldedActor = P;
        P.Collisions = true;
        P.Physics = true;
        P.Gravity = true;

    end

end

end