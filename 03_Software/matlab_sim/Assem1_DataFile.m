% Simscape(TM) Multibody(TM) version: 24.2

% This is a model data file derived from a Simscape Multibody Import XML file using the smimport function.
% The data in this file sets the block parameter values in an imported Simscape Multibody model.
% For more information on this file, see the smimport function help page in the Simscape Multibody documentation.
% You can modify numerical values, but avoid any other changes to this file.
% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiData


%============= RigidTransform =============%

%Initialize the RigidTransform structure array by filling in null values.
smiData.RigidTransform(13).translation = [0.0 0.0 0.0];
smiData.RigidTransform(13).angle = 0.0;
smiData.RigidTransform(13).axis = [0.0 0.0 0.0];
smiData.RigidTransform(13).ID = "";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(1).translation = [0 10.000000000000009 0];  % mm
smiData.RigidTransform(1).angle = 0;  % rad
smiData.RigidTransform(1).axis = [0 0 0];
smiData.RigidTransform(1).ID = "B[Base_joint-1:-:Shoulder-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(2).translation = [0 0 0];  % mm
smiData.RigidTransform(2).angle = 1.1102230246251565e-16;  % rad
smiData.RigidTransform(2).axis = [0 1 0];
smiData.RigidTransform(2).ID = "F[Base_joint-1:-:Shoulder-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(3).translation = [0 550 25.000000000000004];  % mm
smiData.RigidTransform(3).angle = 0;  % rad
smiData.RigidTransform(3).axis = [0 0 0];
smiData.RigidTransform(3).ID = "B[Shoulder-1:-:Elbow-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(4).translation = [0 0 -25.000000000000004];  % mm
smiData.RigidTransform(4).angle = 3.1415926535897931;  % rad
smiData.RigidTransform(4).axis = [1 0 0];
smiData.RigidTransform(4).ID = "F[Shoulder-1:-:Elbow-2]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(5).translation = [0 99.999999999999815 0];  % mm
smiData.RigidTransform(5).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(5).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(5).ID = "B[Base-1:-:Base_joint-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(6).translation = [0 -74.999999999999986 0];  % mm
smiData.RigidTransform(6).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(6).axis = [-0.57735026918962584 -0.57735026918962573 -0.57735026918962573];
smiData.RigidTransform(6).ID = "F[Base-1:-:Base_joint-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(7).translation = [0 50.000000000000043 0];  % mm
smiData.RigidTransform(7).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(7).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(7).ID = "B[Wrist_yaw-1:-:Wrist_pitch-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(8).translation = [-9.0895881515630717e-18 -2.2737367544323206e-13 -7.1054215436898597e-15];  % mm
smiData.RigidTransform(8).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(8).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(8).ID = "F[Wrist_yaw-1:-:Wrist_pitch-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(9).translation = [0 50.000000000000043 25];  % mm
smiData.RigidTransform(9).angle = 0;  % rad
smiData.RigidTransform(9).axis = [0 0 0];
smiData.RigidTransform(9).ID = "B[Wrist_roll-1:-:Wrist_yaw-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(10).translation = [0 -2.2737367544323206e-13 25];  % mm
smiData.RigidTransform(10).angle = 0;  % rad
smiData.RigidTransform(10).axis = [0 0 0];
smiData.RigidTransform(10).ID = "F[Wrist_roll-1:-:Wrist_yaw-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(11).translation = [0 500.00000000000011 0];  % mm
smiData.RigidTransform(11).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(11).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(11).ID = "B[Elbow-2:-:Wrist_roll-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(12).translation = [0 2.2737367544323206e-13 0];  % mm
smiData.RigidTransform(12).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(12).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(12).ID = "F[Elbow-2:-:Wrist_roll-1]";

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(13).translation = [0 0 0];  % mm
smiData.RigidTransform(13).angle = 2.1729349187329321;  % rad
smiData.RigidTransform(13).axis = [-0 -1 -0];
smiData.RigidTransform(13).ID = "RootGround[Base-1]";


%============= Solid =============%
%Center of Mass (CoM) %Moments of Inertia (MoI) %Product of Inertia (PoI)

%Initialize the Solid structure array by filling in null values.
smiData.Solid(7).mass = 0.0;
smiData.Solid(7).CoM = [0.0 0.0 0.0];
smiData.Solid(7).MoI = [0.0 0.0 0.0];
smiData.Solid(7).PoI = [0.0 0.0 0.0];
smiData.Solid(7).color = [0.0 0.0 0.0];
smiData.Solid(7).opacity = 0.0;
smiData.Solid(7).ID = "";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(1).mass = 4.9875924968391452;  % kg
smiData.Solid(1).CoM = [0 49.999999999999908 0];  % mm
smiData.Solid(1).MoI = [23952.081700653842 39591.509239909145 23952.081700653849];  % kg*mm^2
smiData.Solid(1).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(1).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = "Base*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(2).mass = 0.42001655874119237;  % kg
smiData.Solid(2).CoM = [0 -46.578788956508284 0];  % mm
smiData.Solid(2).MoI = [405.33345034848577 496.28131188664497 410.2856188276844];  % kg*mm^2
smiData.Solid(2).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(2).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = "Base_joint*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(3).mass = 1.1929735829734316;  % kg
smiData.Solid(3).CoM = [0 275.00000000000006 0];  % mm
smiData.Solid(3).MoI = [36489.319821807185 384.76156821556685 36482.477701544551];  % kg*mm^2
smiData.Solid(3).PoI = [0 0.012562499160509468 -0.0051790712440987954];  % kg*mm^2
smiData.Solid(3).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = "Shoulder*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(4).mass = 0.098174770424681035;  % kg
smiData.Solid(4).CoM = [0 25.000000000000007 0];  % mm
smiData.Solid(4).MoI = [35.792885050664971 30.679615757712831 35.792885050664971];  % kg*mm^2
smiData.Solid(4).PoI = [0 0 0];  % kg*mm^2
smiData.Solid(4).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(4).opacity = 1;
smiData.Solid(4).ID = "Wrist_pitch*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(5).mass = 0.15468333499875006;  % kg
smiData.Solid(5).CoM = [0.00018924858840689695 37.10801566696729 1.5849471545263391e-05];  % mm
smiData.Solid(5).MoI = [93.345064052545084 54.320727205441671 89.970559615137759];  % kg*mm^2
smiData.Solid(5).PoI = [0.00051882907318194515 8.7821172781740966e-05 0.00035238008928740615];  % kg*mm^2
smiData.Solid(5).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(5).opacity = 1;
smiData.Solid(5).ID = "Wrist_roll*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(6).mass = 0.15468391713078719;  % kg
smiData.Solid(6).CoM = [-0.00018924787619564298 12.891886664063041 1.5849411898558888e-05];  % mm
smiData.Solid(6).MoI = [93.346214908602633 54.32094550495561 89.969990525699146];  % kg*mm^2
smiData.Solid(6).PoI = [-0.00051882931263261386 -0.0021230564763210511 0.00035238294841258478];  % kg*mm^2
smiData.Solid(6).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(6).opacity = 1;
smiData.Solid(6).ID = "Wrist_yaw*:*Default";

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(7).mass = 0.94008039099709417;  % kg
smiData.Solid(7).CoM = [-3.0024028390223886e-07 260.59052319567149 0];  % mm
smiData.Solid(7).MoI = [18113.093041684777 294.64081353903816 18114.838816311589];  % kg*mm^2
smiData.Solid(7).PoI = [0 0.011158238890869605 -0.00011295495581018357];  % kg*mm^2
smiData.Solid(7).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(7).opacity = 1;
smiData.Solid(7).ID = "Elbow*:*Default";


%============= Joint =============%
%X Revolute Primitive (Rx) %Y Revolute Primitive (Ry) %Z Revolute Primitive (Rz)
%X Prismatic Primitive (Px) %Y Prismatic Primitive (Py) %Z Prismatic Primitive (Pz) %Spherical Primitive (S)
%Constant Velocity Primitive (CV) %Lead Screw Primitive (LS)
%Position Target (Pos)

%Initialize the RevoluteJoint structure array by filling in null values.
smiData.RevoluteJoint(6).Rz.Pos = 0.0;
smiData.RevoluteJoint(6).ID = "";

smiData.RevoluteJoint(1).Rz.Pos = 0;  % deg
smiData.RevoluteJoint(1).ID = "[Base_joint-1:-:Shoulder-1]";

smiData.RevoluteJoint(2).Rz.Pos = 179.99999999999997;  % deg
smiData.RevoluteJoint(2).ID = "[Shoulder-1:-:Elbow-2]";

smiData.RevoluteJoint(3).Rz.Pos = -55.500000000000455;  % deg
smiData.RevoluteJoint(3).ID = "[Base-1:-:Base_joint-1]";

smiData.RevoluteJoint(4).Rz.Pos = -0.073295405670673844;  % deg
smiData.RevoluteJoint(4).ID = "[Wrist_yaw-1:-:Wrist_pitch-1]";

smiData.RevoluteJoint(5).Rz.Pos = 0;  % deg
smiData.RevoluteJoint(5).ID = "[Wrist_roll-1:-:Wrist_yaw-1]";

smiData.RevoluteJoint(6).Rz.Pos = 0;  % deg
smiData.RevoluteJoint(6).ID = "[Elbow-2:-:Wrist_roll-1]";

