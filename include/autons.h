#pragma once
#include "JAR-Template/drive.h"

extern Drive chassis;
void default_constants();
void override_R_auton();
void override_L_auton();
void override_R_RED_auton();
void override_L_RED_auton();

// Legacy High Stakes routes for migration reference; not yet rewritten for the Override field.
void L_left_AWP();
void L_right_AWP();
void R_left_AWP();
void R_right_AWP();
void skills_auton();
void red_AWP();
