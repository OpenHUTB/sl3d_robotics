function loc = findCup(ID)

    W = sim3d.World.getWorld(bdroot);
    if ~isempty(W)
        % Pick the Cup object based on serial number
        Robot = W.Root.findBy('ActorName','Robo1','first');
        rLoc=Robot.Children.base_link.WorldTranslation;
        if W.UserData.PlasticCupsSerialNumber > 0
            P=W.UserData.PlasticCups{W.UserData.PlasticCupsSerialNumber}.Parent.Parent.Parent;
            loc3 = P.WorldTranslation - rLoc;
        else
            loc3 = [0 0 0];
        end
        loc = double([loc3(1) -loc3(2)]);
    end
end