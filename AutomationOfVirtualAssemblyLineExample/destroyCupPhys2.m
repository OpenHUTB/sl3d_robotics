function destroyCupPhys2(ShuttleID)

    W = sim3d.World.getWorld(bdroot);
    if ~isempty(W)
        Sh=W.Root.findBy('ActorName',['Shuttle' num2str(ShuttleID)],'first');
        H=Sh.findBy('ActorName','Col_box*','first');

        H.Collisions=true;
        
    end

end