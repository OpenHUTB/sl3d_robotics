function ballID = attachBall(ID)
try
    variantState = get_param([bdroot,'/Variant State'],'Value');
catch
    variantState = '0';
    
    ballID = -1;

    W = sim3d.World.getWorld(bdroot);
    if ~isempty(W)
        % Find the Part object
        P = W.Root.findBy('ActorName',['Ball' num2str(ID)],'first');

        if strcmp(variantState,'0')
            % Activate for Simulation 3D Actor block

            % Change the parent (better API in future)
            P.attachTo(W.UserData.EndEffector2);


            % Turn of the physics and stop all movement
            P.Physics = false;
            P.LinearVelocity = [0 0 0];
            P.AngularVelocity = [0 0 0];


            % Set the relative location to the EndEffector and change the color
            P.Translation = [0 -0.165 0]; 
        else
            % Activate for Simulation 3D Robot block

            ballID = ID;
        end

        % Store the Part in World's UserData structure to make it easily
        % accesible in the detachPart function
        W.UserData.HoldedActor2 = P;
    end

end