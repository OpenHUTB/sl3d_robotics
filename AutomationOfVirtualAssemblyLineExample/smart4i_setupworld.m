function smart4i_setupworld_MP(Actor, World)
% This scripts loads the smart4i assembly from mat file

%% Import mat file
Actor.load('smart4i_scene.mat');
propagate(Actor,'Mobility', sim3d.utils.MobilityTypes.Movable);
propagate(Actor,'Shadows',true);
Obs=World.Root.findBy('ActorName','DefaultViewpoint','first');
Obs.Translation=[-0.7 1.3 1.4];
Obs.Rotation=[0 72 -90];


tool=World.Root.findBy('ActorName','tool','first');
pusher=World.Root.findBy('ActorName','Cup_Pusher_Transform_0001','first');
pusher.Scale(1)=0.7;

tool2=World.Root.findBy('ActorName','Tool2','first');

World.UserData.EndEffector = tool;
World.UserData.EndEffector2 = tool2;
World.UserData.HoldedActor = [];
World.UserData.HoldedActorCup1 = [];
World.UserData.HoldedActorCup2 = [];
World.UserData.HoldedActorCup3 = [];
World.UserData.HoldedActor2 = [];
World.UserData.Destroy = [];

World.UserData.PlasticCups=World.Root.findBy('ActorName','SW_Plastic_Cup_Default_sldprt_Shape*','full');
World.UserData.PlasticCupsSerialNumber=length(World.UserData.PlasticCups);
Container = sim3d.Actor('ActorName', 'Container', 'Mobility', sim3d.utils.MobilityTypes.Movable);
Container.copy(World.UserData.PlasticCups{1});
Container.Translation = [0.2266 -1.6 -2.0];
Container.Scale = [0.01 0.01 0.01];
Container.Color = [0 1 0];
Container.Collisions = true;
Container.PreciseContacts = true;
World.add(Container,Actor);


World.Actors.SW_Floor_Module_Default_sldprt_Shape.Color = [0.92 0.64 0.51];

%% Hide Covers
FW=World;
X=FW.Root.findBy('ActorName','SW_2SC_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_1SB_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_1T1_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_2EBL_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_2NC_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_2T1_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_2WB_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_6EA_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_6NB_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_6SB_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_6T1_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_6WB_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.SuperTrak_Module_Transform.profil_40x40x310_42_Transform.profil_40x40x310_42_Inline.SW_profil_40x40x310_Default_sldprt_Transform.SW_profil_40x40x310_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.SuperTrak_Module_Transform.profil_40x40x310_41_Transform.profil_40x40x310_41_Inline.SW_profil_40x40x310_Default_sldprt_Transform.SW_profil_40x40x310_Default_sldprt_Shape','first');   % not found
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.SuperTrak_Module_Transform.profil_40x40x310_40_Transform.profil_40x40x310_40_Inline.SW_profil_40x40x310_Default_sldprt_Transform.SW_profil_40x40x310_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_7T2_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_2EBR_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_7NA_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.SuperTrak_Module_Transform.profil_40x40x310_39_Transform.profil_40x40x310_39_Inline.SW_profil_40x40x310_Default_sldprt_Transform.SW_profil_40x40x310_Default_sldprt_Shape','first');   % not found
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.SuperTrak_Module_Transform.profil_40x40x310_37_Transform.profil_40x40x310_37_Inline.SW_profil_40x40x310_Default_sldprt_Transform.SW_profil_40x40x310_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','SW_Dummy_Monitor_Default_sldprt_Shape','first');
X.Hidden = true;
% Cups
X=FW.Root.findBy('ActorName','Root.Base.Root.Comau_Module_Transform.Paper_Cup_Tray_With_Cups_Transform.Plastic_Cup_2_Transform.Plastic_Cup_2_Inline.SW_Plastic_Cup_Default_sldprt_Transform.SW_Plastic_Cup_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.Comau_Module_Transform.Paper_Cup_Tray_With_Cups_Transform.Plastic_Cup_8_Transform.Plastic_Cup_8_Inline.SW_Plastic_Cup_Default_sldprt_Transform.SW_Plastic_Cup_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.Comau_Module_Transform.Paper_Cup_Tray_With_Cups_Transform.Plastic_Cup_14_Transform.Plastic_Cup_14_Inline.SW_Plastic_Cup_Default_sldprt_Transform.SW_Plastic_Cup_Default_sldprt_Shape','first');
X.Hidden = true;

X=FW.Root.findBy('ActorName','Root.Base.Root.Comau_Module_Transform.Paper_Cup_Tray_With_Cups_Transform.Plastic_Cup_19_Transform.Plastic_Cup_19_Inline.SW_Plastic_Cup_Default_sldprt_Transform.SW_Plastic_Cup_Default_sldprt_Shape','first');
X.Hidden = true;