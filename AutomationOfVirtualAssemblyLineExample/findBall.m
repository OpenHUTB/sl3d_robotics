function loc = findBall(ID)

W = sim3d.World.getWorld(bdroot);
if ~isempty(W)
    % Find the Ball object
    Robot = W.Root.findBy('ActorName','Robo2','first');
    rLoc=Robot.Children.base_link1671.Translation;
    Ball = W.Root.findBy('ActorName',['Ball' num2str(ID)],'first');
    bLoc=Ball.Translation;
    d=bLoc-rLoc;
    loc=[d(1) -d(2)];
    loc = double(loc);
end

end