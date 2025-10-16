clc; clear; close all;

kinova = KinovaControl('RRT*');
robot = kinova.robot;

kinova.CreatePath();
kinova.GraphPath();
kinova.SimulateMovement();

disp(kinova.robot);

% instead of only having one table for all transforms and gripper states,
% would it be better to have multiple tables for this?