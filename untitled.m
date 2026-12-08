%% ۱. تنظیمات اولیه درخت ربات
hybridRobot = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', 15);

%% ۲. بخش استوارت (۶ درجه آزادی - زنجیره مجازی Z-Up)
% مفاصل انتقالی
bX = rigidBody('TransX'); jX = rigidBodyJoint('jX','prismatic');
jX.JointAxis = [1 0 0]; bX.Joint = jX; addBody(hybridRobot, bX, 'base');

bY = rigidBody('TransY'); jY = rigidBodyJoint('jY','prismatic');
jY.JointAxis = [0 1 0]; bY.Joint = jY; addBody(hybridRobot, bY, 'TransX');

bZ = rigidBody('TransZ'); jZ = rigidBodyJoint('jZ','prismatic');
jZ.JointAxis = [0 0 1]; bZ.Joint = jZ; addBody(hybridRobot, bZ, 'TransY'); % محور ارتفاع

% مفاصل دورانی پلتفرم (Z-Up)
bR = rigidBody('RotRoll'); jR = rigidBodyJoint('jRoll','revolute');
jR.JointAxis = [1 0 0]; bR.Joint = jR; addBody(hybridRobot, bR, 'TransZ');

bP = rigidBody('RotPitch'); jP = rigidBodyJoint('jPitch','revolute');
jP.JointAxis = [0 1 0]; bP.Joint = jP; addBody(hybridRobot, bP, 'RotRoll');

stewartPlate = rigidBody('StewartPlate'); jW = rigidBodyJoint('jYaw','revolute');
jW.JointAxis = [0 0 1]; stewartPlate.Joint = jW; 
addBody(hybridRobot, stewartPlate, 'RotPitch');

%% ۳. بخش بازوی سری با ابعاد اختصاصی شما (Z-Up)

% --- بیس بازو (Base Offset) ---
l1 = rigidBody('Link1'); j1 = rigidBodyJoint('J1','revolute');
% اصلاح شده: فاصله عمودی مرکز پلتفرم تا مفصل اول = 0.17 متر
setFixedTransform(j1, trvec2tform([0 0 0.17])); 
j1.JointAxis = [0 0 1]; l1.Joint = j1; 
addBody(hybridRobot, l1, 'StewartPlate');

% --- لینک ۱ (Link 1) ---
l2 = rigidBody('Link2'); j2 = rigidBodyJoint('J2','revolute');
setFixedTransform(j2, trvec2tform([0 0 0.01])); % طول لینک یک = 0.1 متر
j2.JointAxis = [0 1 0]; l2.Joint = j2; 
addBody(hybridRobot, l2, 'Link1');

% --- لینک ۲ (Link 2) ---
l3 = rigidBody('Link3'); j3 = rigidBodyJoint('J3','revolute');
setFixedTransform(j3, trvec2tform([0 0 0.1])); % طول لینک دو = 0.2 متر
j3.JointAxis = [0 1 0]; l3.Joint = j3; 
addBody(hybridRobot, l3, 'Link2');

% --- لینک ۳ و اند‌افکتور (Link 3 + EE) ---
ee = rigidBody('EE'); eeJoint = rigidBodyJoint('eeJoint','fixed');
% طول لینک سه (0.15) + آفست اند‌افکتور (0.02) = 0.17 متر در راستای Z
setFixedTransform(eeJoint, trvec2tform([0 0 0.075 + 0.01])); 
ee.Joint = eeJoint; addBody(hybridRobot, ee, 'Link3');

%% ۴. نمایش مدل نهایی
showdetails(hybridRobot);
show(hybridRobot);
view(3); grid on; axis equal;
title('9-DOF Hybrid Robot: Final Verified Dimensions (Z-Up)');