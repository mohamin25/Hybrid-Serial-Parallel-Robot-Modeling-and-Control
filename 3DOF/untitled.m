%% ۱. تنظیمات اولیه
hybridRobot = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', 15);

%% ۲. بخش استوارت (۶ درجه آزادی - زنجیره مجازی Z-Up)
% مفاصل انتقالی
bX = rigidBody('TransX'); jX = rigidBodyJoint('jX','prismatic');
jX.JointAxis = [1 0 0]; bX.Joint = jX; addBody(hybridRobot, bX, 'base');

bY = rigidBody('TransY'); jY = rigidBodyJoint('jY','prismatic');
jY.JointAxis = [0 1 0]; bY.Joint = jY; addBody(hybridRobot, bY, 'TransX');

bZ = rigidBody('TransZ'); jZ = rigidBodyJoint('jZ','prismatic');
jZ.JointAxis = [0 0 1]; bZ.Joint = jZ; addBody(hybridRobot, bZ, 'TransY'); % Z محور ارتفاع

% مفاصل دورانی پلتفرم
bR = rigidBody('RotRoll'); jR = rigidBodyJoint('jRoll','revolute');
jR.JointAxis = [1 0 0]; bR.Joint = jR; addBody(hybridRobot, bR, 'TransZ');

bP = rigidBody('RotPitch'); jP = rigidBodyJoint('jPitch','revolute');
jP.JointAxis = [0 1 0]; bP.Joint = jP; % اصلاح شد: انتساب مفصل به بدنه bP
addBody(hybridRobot, bP, 'RotRoll');

stewartPlate = rigidBody('StewartPlate'); jW = rigidBodyJoint('jYaw','revolute');
jW.JointAxis = [0 0 1]; stewartPlate.Joint = jW; 
addBody(hybridRobot, stewartPlate, 'RotPitch');

%% ۳. بخش بازوی سری (۳ درجه آزادی - هماهنگ با Z-Up)
% --- لینک ۱ (پایه بازو) ---
l1 = rigidBody('Link1'); j1 = rigidBodyJoint('J1','revolute');
setFixedTransform(j1, trvec2tform([0 0 0.1])); % نصب در ارتفاع 0.1 متری Z
j1.JointAxis = [0 0 1]; l1.Joint = j1; 
addBody(hybridRobot, l1, 'StewartPlate');

% --- لینک ۲ ---
l2 = rigidBody('Link2'); j2 = rigidBodyJoint('J2','revolute');
setFixedTransform(j2, trvec2tform([0 0 0.2])); % طول لینک 0.2 متر در راستای Z
j2.JointAxis = [0 1 0]; l2.Joint = j2; 
addBody(hybridRobot, l2, 'Link1');

% --- لینک ۳ ---
l3 = rigidBody('Link3'); j3 = rigidBodyJoint('J3','revolute');
setFixedTransform(j3, trvec2tform([0 0 0.2])); 
j3.JointAxis = [0 1 0]; l3.Joint = j3; 
addBody(hybridRobot, l3, 'Link2');

% --- اند‌افکتور (EE) ---
ee = rigidBody('EE'); eeJoint = rigidBodyJoint('eeJoint','fixed');
setFixedTransform(eeJoint, trvec2tform([0 0 0.05])); 
ee.Joint = eeJoint; addBody(hybridRobot, ee, 'Link3');

%% ۴. تایید و نمایش
showdetails(hybridRobot);
show(hybridRobot);
view(3); grid on; axis equal;
title('Fixed 9-DOF Robot: Unified Z-Up System');