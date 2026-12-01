MODULE MugManipulation

    CONST robtarget rRightroll := [[477.90, 46.47, 226.92], [0.192592, 0.081852, -0.724543, 0.656693], [0,0,0,4],[-175,9E9,9E9,9E9,9E9,9E9]];  !funka.men f�r mycket

    ! Live toggles (FlexPendant -> Program Data -> T_ROB_L):
    !   vert_straight_down = TRUE  -> level-finger straight-down vertical pick (FALSE = old tilted orientation)
    !   vert_pre_rotate_z  = 180   -> finish X/Y + Axis 6 rotation at Z >= 180 mm (fine) before descending straight down (0 = off)
    TASK PERS bool vert_straight_down := TRUE;
    TASK PERS num vert_pre_rotate_z := 180;
    ! Dynamic Z bounds (mm): shift Python z_compensate (nominal ~51 mm) onto each pose's standard Z
    ! (65 upright, 35 upside_down, vert_base_z side) when raw Z is inside [dyn_z_min_safe, dyn_z_max_safe]
    TASK PERS bool use_dynamic_z := TRUE;
    TASK PERS num dyn_z_nominal := 51;
    TASK PERS num dyn_z_min_safe := 30;
    TASK PERS num dyn_z_max_safe := 85;
    TASK PERS num dyn_z_table_floor := 30;
    ! Tool-frame RelTool offset [dX sideways, dY up/down, dZ depth] (mm) for upright/upside-down normal approach
    TASK PERS pos reltool_normal := [0, 0, 20];

    VAR num prev_failed_approach := 0;
    VAR pos prev_failed_entry_pos := [0, 0, 0];

    ! Safe CalcJointT wrapper that catches joint-limit and out-of-reach errors cleanly
    LOCAL FUNC bool TryCalcJointT(robtarget pt, INOUT jointtarget j_out)
        j_out := CalcJointT(pt, tGripper);
        RETURN TRUE;
    ERROR
        IF ERRNO = ERR_ROBLIMIT OR ERRNO = ERR_OUTSIDE_REACH THEN
            RETURN FALSE;
        ENDIF
        RAISE;
    ENDFUNC

    ! Solve joint angles for pt and unwind Axis 6 into [-180, +180] deg (>= 49 deg from +-229 limit)
    LOCAL FUNC bool SolveSafeJoints(robtarget pt, INOUT jointtarget j_out)
        CONST num cf6_vals{6} := [0, -1, 1, -2, 2, -3];
        CONST num cf1_vals{4} := [-1, 0, -2, 1];
        CONST num cf4_vals{8} := [0, -1, 1, -2, 2, -3, 3, -4];
        VAR robtarget cand;
        VAR jointtarget j_curr;
        VAR jointtarget j_cand;
        VAR jointtarget j_best;
        VAR bool found := FALSE;
        VAR num best_cost := 9E9;
        VAR num cost;
        VAR num i1;
        VAR num i4;
        VAR num i6;
        VAR num pass;
        VAR num cfx_try;
        VAR bool cf6_hit;

        j_curr := CJointT();

        ! Tier 1: Keep pt's own cf1, cf4, cfx, extax and search cf6 closest to 0 deg first
        cand := pt;
        FOR i6 FROM 1 TO 6 DO
            cand.robconf.cf6 := cf6_vals{i6};
            IF TryCalcJointT(cand, j_cand) THEN
                IF Abs(j_cand.robax.rax_4) <= 220 THEN
                    j_out := j_cand;
                    WHILE j_out.robax.rax_6 > 180 DO
                        j_out.robax.rax_6 := j_out.robax.rax_6 - 360;
                    ENDWHILE
                    WHILE j_out.robax.rax_6 < -180 DO
                        j_out.robax.rax_6 := j_out.robax.rax_6 + 360;
                    ENDWHILE
                    RETURN TRUE;
                ENDIF
            ENDIF
        ENDFOR

        ! Tier 2: Search across cf1/cf4 quadrants (pass 1: current extax, pass 2: pSafeEntryOvanC extax, pass 3: cfx=5, pass 4-5: far-reach elbow)
        FOR pass FROM 1 TO 5 DO
            cand := pt;
            IF pass = 2 THEN
                cand.extax := pSafeEntryOvanC.extax;
                cand.robconf.cfx := pSafeEntryOvanC.robconf.cfx;
            ELSEIF pass = 3 THEN
                cand.robconf.cfx := 5;
            ELSEIF pass = 4 THEN
                cand.extax.eax_a := -160;
                cand.robconf.cfx := 4;
            ELSEIF pass = 5 THEN
                cand.extax.eax_a := -140;
                cand.robconf.cfx := 4;
            ENDIF
            cfx_try := cand.robconf.cfx;
            FOR i1 FROM 1 TO 4 DO
                cand.robconf.cf1 := cf1_vals{i1};
                FOR i4 FROM 1 TO 8 DO
                    cand.robconf.cf4 := cf4_vals{i4};
                    cand.robconf.cfx := cfx_try;
                    cf6_hit := FALSE;
                    FOR i6 FROM 1 TO 6 DO
                        IF NOT cf6_hit THEN
                            cand.robconf.cf6 := cf6_vals{i6};
                            IF TryCalcJointT(cand, j_cand) THEN
                                cf6_hit := TRUE;
                                cost := Abs(j_cand.robax.rax_1 - j_curr.robax.rax_1) + Abs(j_cand.robax.rax_2 - j_curr.robax.rax_2);
                                cost := cost + Abs(j_cand.robax.rax_3 - j_curr.robax.rax_3) + Abs(j_cand.robax.rax_4 - j_curr.robax.rax_4);
                                cost := cost + Abs(j_cand.robax.rax_5 - j_curr.robax.rax_5);
                                IF Abs(j_cand.extax.eax_a) < 1000 AND Abs(j_curr.extax.eax_a) < 1000 THEN
                                    cost := cost + Abs(j_cand.extax.eax_a - j_curr.extax.eax_a);
                                ENDIF
                                IF Abs(j_cand.robax.rax_4) > 220 THEN
                                    cost := cost + 500;
                                ENDIF
                                IF cost < best_cost THEN
                                    best_cost := cost;
                                    j_best := j_cand;
                                    found := TRUE;
                                ENDIF
                            ENDIF
                        ENDIF
                    ENDFOR
                ENDFOR
            ENDFOR
            IF found THEN
                j_out := j_best;
                WHILE j_out.robax.rax_6 > 180 DO
                    j_out.robax.rax_6 := j_out.robax.rax_6 - 360;
                ENDWHILE
                WHILE j_out.robax.rax_6 < -180 DO
                    j_out.robax.rax_6 := j_out.robax.rax_6 + 360;
                ENDWHILE
                RETURN TRUE;
            ENDIF
        ENDFOR

        RETURN FALSE;
    ENDFUNC

    ! Move to entry_pt via MoveAbsJ with Axis 6 unwound to the safest +-360 deg turn
    ! (also checks Axis 6 drift down to lookahead_pt so vertical MoveL descent never hits +-229 deg)
    LOCAL PROC MoveSafeAxis6(robtarget entry_pt, robtarget lookahead_pt, speeddata spd, zonedata zn)
        CONST num shifts{3} := [0, -360, 360];
        VAR jointtarget j_entry;
        VAR jointtarget j_grasp;
        VAR robtarget solved_entry;
        VAR robtarget cand_grasp;
        VAR num delta_j6;
        VAR num end_j6;
        VAR num shift_try;
        VAR num best_shift := 0;
        VAR num best_peak := 9E9;
        VAR num peak_try;
        VAR num s0;
        VAR num s1;
        VAR num k;

        IF SolveSafeJoints(entry_pt, j_entry) THEN
            ! If a vertical grasp lookahead point was given, minimize worst Axis 6 peak across entry -> grasp
            IF VectMagn(lookahead_pt.trans - entry_pt.trans) > 1 THEN
                solved_entry := CalcRobT(j_entry, tGripper);
                cand_grasp := lookahead_pt;
                cand_grasp.robconf := solved_entry.robconf;
                cand_grasp.extax := solved_entry.extax;
                IF SolveSafeJoints(cand_grasp, j_grasp) THEN
                    delta_j6 := j_grasp.robax.rax_6 - j_entry.robax.rax_6;
                    WHILE delta_j6 > 180 DO
                        delta_j6 := delta_j6 - 360;
                    ENDWHILE
                    WHILE delta_j6 < -180 DO
                        delta_j6 := delta_j6 + 360;
                    ENDWHILE
                    end_j6 := j_entry.robax.rax_6 + delta_j6;

                    FOR k FROM 1 TO 3 DO
                        shift_try := shifts{k};
                        s0 := j_entry.robax.rax_6 + shift_try;
                        s1 := end_j6 + shift_try;
                        peak_try := Abs(s0);
                        IF Abs(s1) > peak_try THEN
                            peak_try := Abs(s1);
                        ENDIF
                        IF peak_try < best_peak AND peak_try <= 220 THEN
                            best_peak := peak_try;
                            best_shift := shift_try;
                        ENDIF
                    ENDFOR
                    j_entry.robax.rax_6 := j_entry.robax.rax_6 + best_shift;
                ENDIF
            ENDIF

            TPWrite "SafeJ6 MoveAbsJ rax6=" \Num:=Round(j_entry.robax.rax_6 \Dec:=1);
            MoveAbsJ j_entry, spd, zn, tGripper;
        ELSE
            TPWrite "SafeJ6 fallback to MoveJ";
            MoveJ entry_pt, spd, zn, tGripper;
        ENDIF
    ENDPROC

    ! Singularity-free rotation matrix (columns x, y, z) to unit quaternion (safe at 180 deg)
    LOCAL FUNC orient RotMatToOrient(pos x, pos y, pos z)
        VAR orient q;
        VAR num tr;
        VAR num s;

        tr := x.x + y.y + z.z;
        IF tr > 0 THEN
            s := 2.0 * Sqrt(tr + 1.0);
            q.q1 := 0.25 * s;
            q.q2 := (y.z - z.y) / s;
            q.q3 := (z.x - x.z) / s;
            q.q4 := (x.y - y.x) / s;
        ELSEIF (x.x > y.y) AND (x.x > z.z) THEN
            s := 2.0 * Sqrt(1.0 + x.x - y.y - z.z);
            q.q1 := (y.z - z.y) / s;
            q.q2 := 0.25 * s;
            q.q3 := (y.x + x.y) / s;
            q.q4 := (z.x + x.z) / s;
        ELSEIF y.y > z.z THEN
            s := 2.0 * Sqrt(1.0 + y.y - x.x - z.z);
            q.q1 := (z.x - x.z) / s;
            q.q2 := (y.x + x.y) / s;
            q.q3 := 0.25 * s;
            q.q4 := (z.y + y.z) / s;
        ELSE
            s := 2.0 * Sqrt(1.0 + z.z - x.x - y.y);
            q.q1 := (x.y - y.x) / s;
            q.q2 := (z.x + x.z) / s;
            q.q3 := (z.y + y.z) / s;
            q.q4 := 0.25 * s;
        ENDIF

        RETURN NOrient(q);
    ENDFUNC

    ! Build from-above gripper orientation with strictly horizontal jaw line (toolX.z = 0)
    ! pitch_deg = 0 gives pure vertical straight-down (toolZ = [0, 0, -1]);
    ! pitch_deg > 0 pitches along mug barrel toward shoulder while keeping both fingers at identical Z
    LOCAL FUNC orient BuildLevelFingerOrient(pos mug_pos, pos mug_norm, num pitch_deg)
        CONST pos shoulder_ref := [150, 140, 460];
        VAR pos hy;
        VAR pos ax_x;
        VAR pos ax_y;
        VAR pos ax_z;
        VAR pos to_sh;
        VAR num sgn;

        hy := [mug_norm.x, mug_norm.y, 0];
        IF VectMagn(hy) < 0.001 THEN
            hy := [1, 0, 0];
        ELSE
            hy := hy / VectMagn(hy);
        ENDIF

        ax_x := CrossProd(hy, [0, 0, -1]);
        ax_x := ax_x / VectMagn(ax_x);

        IF Abs(pitch_deg) < 0.01 THEN
            ax_z := [0, 0, -1];
        ELSE
            to_sh := shoulder_ref - mug_pos;
            IF DotProd(to_sh, hy) >= 0 THEN
                sgn := 1;
            ELSE
                sgn := -1;
            ENDIF
            ax_z := hy * (-sgn * Sin(pitch_deg)) + [0, 0, -Cos(pitch_deg)];
            ax_z := ax_z / VectMagn(ax_z);
        ENDIF

        ax_y := CrossProd(ax_z, ax_x);
        ax_y := ax_y / VectMagn(ax_y);

        RETURN RotMatToOrient(ax_x, ax_y, ax_z);
    ENDFUNC

    ! Verify pt is kinematically reachable with fixed external axis ref_ext (for MoveL compatibility)
    LOCAL FUNC bool CanReachAtExtax(robtarget pt, confdata ref_conf, extjoint ref_ext)
        CONST num cf6_vals{6} := [0, -1, 1, -2, 2, -3];
        CONST num cf1_vals{4} := [-1, 0, -2, 1];
        CONST num cf4_vals{8} := [0, -1, 1, -2, 2, -3, 3, -4];
        VAR robtarget cand;
        VAR jointtarget j_tmp;
        VAR num i1;
        VAR num i4;
        VAR num i6;

        cand := pt;
        cand.robconf := ref_conf;
        cand.extax := ref_ext;
        FOR i6 FROM 1 TO 6 DO
            cand.robconf.cf6 := cf6_vals{i6};
            IF TryCalcJointT(cand, j_tmp) THEN
                RETURN TRUE;
            ENDIF
        ENDFOR

        cand.robconf.cfx := ref_conf.cfx;
        FOR i1 FROM 1 TO 4 DO
            cand.robconf.cf1 := cf1_vals{i1};
            FOR i4 FROM 1 TO 8 DO
                cand.robconf.cf4 := cf4_vals{i4};
                FOR i6 FROM 1 TO 4 DO
                    cand.robconf.cf6 := cf6_vals{i6};
                    IF TryCalcJointT(cand, j_tmp) THEN
                        RETURN TRUE;
                    ENDIF
                ENDFOR
            ENDFOR
        ENDFOR

        RETURN FALSE;
    ENDFUNC

    ! Choose straight-down (0 deg) orientation if reachable, else minimal level-finger barrel pitch,
    ! updating seed_rt.robconf/extax so high_entry, entry_point, and target share a reachable elbow posture
    LOCAL FUNC orient SolveVerticalPickOrient(pos mug_pos_final, pos mug_norm, INOUT robtarget seed_rt, orient fallback_rot)
        CONST num pitch_list{5} := [0, 6, 12, 18, 24];
        VAR orient cand_rot;
        VAR pos cand_dir;
        VAR robtarget cand_target;
        VAR robtarget cand_entry;
        VAR robtarget cand_high;
        VAR robtarget cand_grasp;
        VAR robtarget solved_grasp;
        VAR jointtarget j_grasp_chk;
        VAR num cand_high_z;
        VAR bool high_ok;
        VAR num p_idx;

        FOR p_idx FROM 1 TO 5 DO
            cand_rot := BuildLevelFingerOrient(mug_pos_final, mug_norm, pitch_list{p_idx});
            cand_dir := RotatePointUsingQuaternion([0, 0, 1], cand_rot);
            IF VectMagn(cand_dir) > 0.0001 THEN
                cand_dir := cand_dir / VectMagn(cand_dir);
            ENDIF

            cand_target := seed_rt;
            cand_target.rot := cand_rot;
            cand_target.trans := mug_pos_final - cand_dir * vert_pullback;

            cand_entry := cand_target;
            IF mug_pos_final.x > xval THEN
                cand_entry.trans := cand_target.trans + [0, 0, vert_standoff_far];
            ELSE
                cand_entry.trans := cand_target.trans + [0, 0, vert_standoff_close];
            ENDIF

            cand_high_z := vert_pre_rotate_z;
            IF (cand_high_z > 0) AND (cand_target.trans.z + 135 > cand_high_z) THEN
                cand_high_z := cand_target.trans.z + 135;
            ENDIF
            cand_high := cand_target;
            cand_high.trans.z := cand_high_z;

            cand_grasp := cand_target;
            cand_grasp.trans.z := cand_target.trans.z + 10;

            IF SolveSafeJoints(cand_grasp, j_grasp_chk) THEN
                solved_grasp := CalcRobT(j_grasp_chk, tGripper);
                IF CanReachAtExtax(cand_entry, solved_grasp.robconf, solved_grasp.extax) THEN
                    high_ok := TRUE;
                    IF cand_high_z > 0 THEN
                        high_ok := CanReachAtExtax(cand_high, solved_grasp.robconf, solved_grasp.extax);
                    ENDIF
                    IF high_ok THEN
                        seed_rt.robconf := solved_grasp.robconf;
                        seed_rt.extax := solved_grasp.extax;
                        TPWrite "StraightDown pitch=" \Num:=pitch_list{p_idx};
                        RETURN cand_rot;
                    ENDIF
                ENDIF
            ENDIF
        ENDFOR

        TPWrite "StraightDown out of reach -> fallback";
        RETURN fallback_rot;
    ENDFUNC

    ! fetch up mug
    PROC FetchMug(pos mug_position, num offset_lenght, pos mug_normal)
        VAR robtarget target;
        VAR orient hand_rotation;
        VAR pos offset_dir;
        VAR robtarget entry_point;
        VAR robtarget high_entry;
        VAR robtarget settled_entry;
        VAR robtarget grasp_preview;
        VAR num high_z := 0;
        VAR num open_mm;
        VAR num close_mm;
        VAR pos current_offset := [0, 0, 0];
        VAR num standoff_dist := 65;
        VAR bool is_upright := FALSE;
        VAR num current_approach := 0;
        VAR num std_z := 35;
        VAR num raw_z := 0;

        is_upright := (Abs(mug_normal.z) > 0.5);

        ! Standard fallback Z height: upright=65, upside_down=35, vertical/side=vert_base_z
        IF is_upright THEN
            IF Round(mug_normal.z \Dec:=1) = 1.0 THEN
                std_z := 65; !55
            ELSE
                std_z := 35; !45
            ENDIF
        ELSE
            std_z := vert_base_z;
        ENDIF

        ! Apply dynamic z_compensate variation on top of pose height (65 upright, 35 upside_down, vert_base_z side),
        ! falling back to std_z if raw Python Z is out of safe range (e.g. <=25 mm) and clamping above table floor
        raw_z := mug_position.z;
        IF use_dynamic_z AND (raw_z >= dyn_z_min_safe) AND (raw_z <= dyn_z_max_safe) THEN
            mug_position.z := std_z + (raw_z - dyn_z_nominal);
            IF mug_position.z < dyn_z_table_floor THEN
                mug_position.z := dyn_z_table_floor;
            ENDIF
            TPWrite "Dynamic fetch Z=" \Num:=Round(mug_position.z \Dec:=1);
        ELSE
            TPWrite "Z unsafe/off (" + NumToStr(raw_z, 1) + ") -> fallback std Z=" \Num:=std_z;
            mug_position.z := std_z;
        ENDIF

        ! Clamp X and Y to prevent hitting the basket
        IF mug_position.y < -35 THEN
            mug_position.y := -35;
        ENDIF

        ! Default orientation from surface normal calculation
        hand_rotation := NormalToOrientationSemiOptimal(mug_position, mug_normal);

        ! Open gripper wide in advance
        cycleGripOutDone := FALSE;
        ClkReset cycleClock;
        ClkStart cycleClock;
        g_GripOut;
        gripper_position := g_GetPos();
        TPWrite "gripper before" \Num:=gripper_position;
        ErrWrite \I, "gripper before: " + NumToStr(gripper_position, 3) + " mm", "";

        ! Determine approach region first so switching approaches on retry triggers a safe retract
        target := CRobT(\Tool := tGripper);
        IF (prev_failed_approach <> 0 AND VectMagn(target.trans - prev_failed_entry_pos) > 20) THEN
            prev_failed_approach := 0;
        ENDIF

        IF (RobName() = "ROB_L" AND mug_position.x > xval AND mug_position.y <= 215) THEN
            current_approach := 1;
        ELSEIF (RobName() = "ROB_L" AND mug_position.x <= xval AND mug_position.y <= 215) THEN
            current_approach := 2;
        ELSEIF (RobName() = "ROB_L" AND mug_position.y > 215) THEN
            current_approach := 3;
        ELSE
            current_approach := 4;
        ENDIF

        ! If retrying and switching between different approach methods, retract safely first
        IF (prev_failed_approach <> 0 AND prev_failed_approach <> current_approach) THEN
            TPWrite "Switching approach on retry - retracting to home first";
            IF target.trans.z < 200 THEN
                ConfL \Off;
                SingArea \Wrist;
                target.trans.z := 200;
                MoveL target, v1500, z50, tGripper;
                SingArea \Off;
            ENDIF
            moveToHomeTarget;
        ENDIF

        ! Select approach offsets and orientation based on mug workspace region
        IF current_approach = 1 THEN
            TPWrite "normal approach";

            IF is_upright THEN
                current_offset := offset_normal;
                ! Safe transit waypoint in the corridor
                MoveJ pSafeEntryNormalC, transit_speed, fine, tGripper;
                hand_rotation := [0.653281, 0.653281, 0.270598, 0.270598];
            ELSE
                MoveSafeAxis6 pSafeEntryOvanC, pSafeEntryOvanC, transit_speed, fine;
                TPWrite "From Above";
                hand_rotation := NormalToOrientationSemiOptimal(mug_position, mug_normal);
            ENDIF

        ELSEIF current_approach = 2 THEN
            TPWrite "Left side approach";

            IF is_upright THEN
                current_offset := offset_left;
                hand_rotation := [0.7, 0.71, 0, -0.036];
            ELSE
                TPWrite "Close From Above";
                hand_rotation := NormalToOrientationSemiOptimal(mug_position, mug_normal);
            ENDIF

        ELSEIF current_approach = 3 THEN
            TPWrite"90 grad";
            IF mug_position.x > 560 THEN
                TPWrite "longst";
                pSafeEntryNormalV.trans := pSafeEntryNormalC.trans + [0,0,95];
                MoveJ pSafeEntryNormalV,transit_speed, z10, tGripper;
             !  mug_position.x := 600;
             !   mug_position.x := mug_position.x - 10;
            ENDIF
            IF is_upright THEN
                current_offset := offset_center;
                pSafeEntryNormalV.trans := pSafeEntryNormalC.trans + [-12,-95.85,-50];
                MoveJ pSafeEntryNormalV, transit_speed,fine,tGripper;       ![210.42,254.15,50]
                hand_rotation := [0.5,0.5,0.5,0.5];
            ELSE
                TPWrite "From above, y>yval";
                MoveSafeAxis6 pSafeEntryOvanC, pSafeEntryOvanC, transit_speed, fine;
                hand_rotation := NormalToOrientationSemiOptimal(mug_position,mug_normal);
            ENDIF

        ELSE
            TPWrite "Default approach";
            current_offset := offset_center;
            hand_rotation := NormalToOrientationSemiOptimal(mug_position, mug_normal);
        ENDIF

        ! Orientation-specific offsets for lying-down (vertical) mugs (replace region offset)
        IF NOT is_upright THEN
            IF Abs(mug_normal.x) >= Abs(mug_normal.y) THEN
                IF mug_normal.x >= 0 THEN
                    current_offset := offset_back;
                    TPWrite "Side offset: Back";
                ELSE
                    current_offset := offset_front;
                    TPWrite "Side offset: Front";
                ENDIF
            ELSE
                IF mug_normal.y < 0 THEN
                    current_offset := offset_left_side;
                    TPWrite "Side offset: left_side";
                ELSE
                    current_offset := offset_right_side;
                    TPWrite "Side offset: right_side";
                ENDIF
            ENDIF
            ! Preserve 11-19 RAPID +35 mm Z clearance for 90 grad from-above picks
            IF current_approach = 3 THEN
                current_offset.z := current_offset.z + vert_z_extra_90grad;
            ENDIF
        ENDIF

        ! Keep legacy global offset variables updated
        x_offset := current_offset.x;
        y_offset := current_offset.y;
        z_offset := current_offset.z;

        ! Calculate unit approach direction collinear with the gripper tool Z-axis
        offset_dir := RotatePointUsingQuaternion([0, 0, 1], hand_rotation);
        IF is_upright THEN
            ! For upright mugs, force offset_dir.z = 0 to guarantee strictly constant Z horizontal glide
            offset_dir.z := 0;
        ENDIF
        IF VectMagn(offset_dir) > 0.0001 THEN
            offset_dir := offset_dir / VectMagn(offset_dir);
        ENDIF

        target := CRobT(\Tool := tGripper);
        ConfJ \Off;
        ConfL \Off;

        TPWrite "mugs raw pos:" \Pos:=mug_position;
        ! Apply calibration offset and normal-dependent height adjustment
        mug_position := mug_position + current_offset + [0, 0, 1] * zOffset(mug_normal);

        TPWrite "mugs after offsets pos:" \Pos:=mug_position;

        IF (NOT is_upright) AND vert_straight_down THEN
            hand_rotation := SolveVerticalPickOrient(mug_position, mug_normal, target, hand_rotation);
            offset_dir := RotatePointUsingQuaternion([0, 0, 1], hand_rotation);
            IF VectMagn(offset_dir) > 0.0001 THEN
                offset_dir := offset_dir / VectMagn(offset_dir);
            ENDIF
        ENDIF

        target.rot := hand_rotation;
        ! Position TCP slightly in front of mug center so jaws center cleanly
        IF is_upright THEN
            target.trans := mug_position - offset_dir * 10;
        ELSE
            target.trans := mug_position - offset_dir * vert_pullback;
        ENDIF
        IF (current_approach = 1) AND is_upright THEN
            target := RelTool(target, reltool_normal.x, reltool_normal.y, reltool_normal.z);
        ENDIF
        TPWrite "target grasp pos:" \Pos:=target.trans;

        ! Compute collinear entry standoff point (and high pre-rotation point above mug)
        entry_point := target;
        entry_point.rot := hand_rotation;
        high_z := 0;
        IF is_upright THEN
            ! Pure collinear standoff along gripper axis at constant Z
            entry_point.trans := target.trans - offset_dir * standoff_dist;
            high_entry := entry_point;
        ELSE
            ! Side mug: vertical standoff from above
            IF (mug_position.x > xval) THEN
                entry_point.trans := target.trans + [0, 0, vert_standoff_far];
            ELSE
                entry_point.trans := target.trans + [0, 0, vert_standoff_close];
            ENDIF
            high_z := vert_pre_rotate_z;
            IF (high_z > 0) AND (target.trans.z + 135 > high_z) THEN
                high_z := target.trans.z + 135;
            ENDIF
            high_entry := entry_point;
            IF high_z > 0 THEN
                high_entry.trans.z := high_z;
            ENDIF
        ENDIF

        ! Update persistent robtargets for station/variable inspection
        IF (mug_position.x > xval) THEN
            pSafeEntryNormalV := entry_point;
        ELSE
            pSafeEntryLeft := entry_point;
        ENDIF

        ! Move above the mug and finish 100% of Axis 6 rotation high in the air BEFORE descending
        IF is_upright THEN
            MoveJ entry_point, transit_speed, fine, tGripper;
        ELSE
            grasp_preview := target;
            grasp_preview.trans.z := grasp_preview.trans.z + 10;
            IF (high_z > 0) AND (entry_point.trans.z < high_z) THEN
                ! Far/mid mugs (entry_point Z=65 is inside mug height): pre-rotate at Z>=180 (fine) first!
                MoveSafeAxis6 high_entry, grasp_preview, transit_speed, fine;
            ELSE
                ! Close mugs (entry_point Z=325 is already high): pre-rotate at entry_point (fine)
                MoveSafeAxis6 entry_point, grasp_preview, transit_speed, fine;
            ENDIF
        ENDIF

        ! Refresh configuration after MoveJ/MoveAbsJ so linear moves match settled posture
        settled_entry := CRobT(\Tool := tGripper);
        target.robconf := settled_entry.robconf;
        target.extax := settled_entry.extax;
        entry_point.robconf := settled_entry.robconf;
        entry_point.extax := settled_entry.extax;
        high_entry.robconf := settled_entry.robconf;
        high_entry.extax := settled_entry.extax;

        ! Smooth wrist interpolation when vertical side-mug lifts pass near Axis 5 = 0
        SingArea \Wrist;

        ! Pure vertical straight-down descent with rotation already locked
        IF (NOT is_upright) AND (high_z > 0) THEN
            IF entry_point.trans.z < high_z THEN
                MoveL entry_point, pick_speed, z5, tGripper;
            ELSEIF entry_point.trans.z > high_z + 15 THEN
                MoveL high_entry, pick_speed, fine, tGripper;
            ENDIF
        ENDIF

        ! Smooth collinear linear glide directly into the mug along gripper axis
        open_mm := g_GetPos();
        ErrWrite \I, "open_mm: " + NumToStr(open_mm, 3) + "mm", "";
        target.trans.z := target.trans.z + 10;
        MoveL target, v300, fine, tGripper; !150
        IF (mug_normal.z < -0.5) THEN
            target.trans.z := target.trans.z - 15;
            MoveL target, v1500, fine, tGripper; !150
        ENDIF

        ! Grip the mug
        WaitTime(0.5);
        IF is_upright THEN
            g_GripIn \HoldForce:=4;
        ELSE
            g_GripIn \HoldForce:=vert_hold_force;
        ENDIF

        close_mm := 1;
        ErrWrite \I, "close_mm: " + NumToStr(close_mm, 3) + "mm", "";

        ! If empty grasp, open gripper and retract straight up above mug before any retry rotation
        IF (close_mm = 0) THEN 
            TPWrite "Empty grasp, return collinearly to entry";
            g_GripOut;
            IF (NOT is_upright) AND (high_z > entry_point.trans.z) THEN
                MoveL high_entry, v1500, fine, tGripper;
                prev_failed_entry_pos := high_entry.trans;
            ELSE
                MoveL entry_point, v1500, z200, tGripper; !150 fine
                prev_failed_entry_pos := entry_point.trans;
            ENDIF
            SingArea \Off;
            prev_failed_approach := current_approach;
            shared_movement_left.flag := flag_nothing;
            RETURN;
        ENDIF

        ! Lift mug up slightly, then retract along tool approach axis
        MoveL Offs(target, 0, 0, 130), movement_speed, z50, tGripper;
        WaitTime(0.2);
        target.trans := mug_position - offset_dir * offset_lenght + [0, 20, 130];

        MoveL target, v1500, z50, tGripper; !500
        SingArea \Off;
        prev_failed_approach := 0;
    ENDPROC
    
  
PROC handOverSequence(pos mug_normal)
        VAR robtarget target;
        VAR pos offset_dir;
        VAR pos target_pos;
        ! Stagger the height so the grippers are on different levels of the mug
        CONST num handover_z_offset := 23; 
        CONST num handover_y_offset := -8;
        VAR bool is_upside_down := FALSE;
       
        is_upside_down := (mug_normal.z < -0.5);
        target := CRobT(\Tool := tGripper);
        
        ! Force standard handover orientation (opposite Y direction to meet Right Arm)
        target.rot := MugHandOverOrient();
        offset_dir := RotatePointUsingQuaternion([0,0,1], target.rot);
        
        ConfJ \Off;

        IF (RobName() = "ROB_R") THEN
            ! RECEIVER ROLE (RIGHT ARM)
            target_pos := shared_movement_right.hand_over_pose.position;
            target_pos.z := target_pos.z + handover_z_offset;
            target_pos.y := target_pos.y + handover_y_offset;

            target.trans := target_pos - 100 * offset_dir;
            MovementProc target, step_size, max_magnitude, v800;
            g_GripOut; 
            MoveL target, v1500, fine, tGripper; !800
            shared_movement_right.wait_flag := FALSE; 
            
            WaitUntil shared_movement_right.wait_flag = TRUE;  
            
            target.trans := target_pos;
            MoveL target, v500, fine, tGripper; !300
            
            g_GripIn \HoldForce:=20;
            WaitTime 0.3; 
            shared_movement_right.wait_flag := FALSE; 

        ELSE
            ! GIVER ROLE (LEFT ARM)
            target_pos := shared_movement_left.hand_over_pose.position;
            target.trans := target_pos;
            
            ! Roll transition while lifting ONLY if NOT upside-down
            IF is_upside_down THEN
                TPWrite "ROB_L Handover: upside-down (skip wrist flip roll)";
            ELSE
                TPWrite "ROB_L Handover: upright (wrist flip roll)";
                MoveSafeAxis6 rRightroll, rRightroll, vmax, z200;
            ENDIF
            
            ! Move to 15mm horizontal pre-dock at full Z=250 height first
            target.trans := target_pos + [0, 15, 0];
            MovementProc target, step_size, max_magnitude, movement_speed;
            MoveL target, movement_speed, z1, tGripper;
            
            ! Final 15mm horizontal docking move into meeting point
            target.trans := target_pos;
            MoveL target, movement_speed, fine, tGripper;
            
            ! Left arm is now stopped at meeting point; trigger Right arm's final 100mm approach
            shared_movement_left.wait_flag := FALSE; 
            
            ! Wait for Right arm to glide in and secure the grip
            WaitUntil shared_movement_left.wait_flag = TRUE; 
            g_GripOut;
            WaitTime 0.2;
            
            ! Retreat safely 150mm away from the mug
            target.trans := target.trans - offset_dir*150;
            MoveL target, movement_speed, fine, tGripper;
            
            ! Signal handover completion immediately so Right arm can proceed to tray
            shared_movement_left.wait_flag := FALSE;
            
            ! Move left arm completely back to home position in parallel with Right arm movement
            moveToHomeTarget;
            
            !end timer
            WaitUntil cycleGripOutDone;
            ClkStop cycleClock;
            TPWrite "Cycle time (s): "\Num:=ClkRead(cycleClock);
            ErrWrite \I, "Cycle time(s): " + NumToStr(ClkRead(cycleClock), 3) + " s", "";
        ENDIF        
    ENDPROC
        
    ! leave mug with dynamic coordinates
   PROC LeaveMug(pos mug_end_position, pos mug_end_normal, num offset_lenght)
        VAR robtarget target;
        VAR orient hand_rotation;
        VAR pos offset;
        
        hand_rotation := NormalToOrientationSemiOptimal(mug_end_position,mug_end_normal);
        offset := [0,0,1]*offset_lenght; 
        target := CRobT(\Tool := tGripper);
        ConfJ \Off;

        ! 1. Move to hover position
        target.rot := hand_rotation;
        target.trans := mug_end_position + offset;
        MovementProc target,step_size,max_magnitude,v1500; ! movement speed
        
        ! 2. ADDITIONAL ROTATION: Spin 90 degrees around Tool Z before dropping
        target.rot := target.rot * OrientZYX(90, 0, 0);
        MoveL target, movement_speed, fine, tGripper;
        WaitTime 0.1;
        
        ! 3. Lower to placement
        target.trans := mug_end_position;
        moveL target,movement_speed,fine,tGripper;
        
        g_GripOut;
        WaitTime 0.2;
        
        ! 4. Retreat
        target.trans := mug_end_position + offset;
        moveL target,movement_speed,z50,tGripper;
   ENDPROC
   
    ! leave mug with hardcoded basket position
    PROC LeaveMugV2()
        VAR robtarget end_target;
        ! Standard approach target
        end_target := [[513.42,-441.85,110.96],[0.353418,-0.368452,0.597902,-0.617941],[1,1,1,4],[-179.943,9E+09,9E+09,9E+09,9E+09,9E+09]];
        
        ConfJ \On;
        
        ! 1. Move to hover position above basket
        MoveJ end_target, movement_speed, z50, tGripper;
        
        ! 2. ADDITIONAL ROTATION: Re-orient the wrist 90 degrees
        ! This ensures the mug is facing the desired direction in the basket
        end_target.rot := end_target.rot * OrientZYX(90, 0, 0);
        MoveL end_target, movement_speed, fine, tGripper;
        
        ! 3. Lower into the basket slots
        MoveL Offs(end_target, 0, 0, -60), movement_speed, fine, tGripper;
        
        g_GripOut;
        WaitTime 0.2;
        
        ! 4. Retreat
        MoveL end_target, movement_speed, fine, tGripper;
   ENDPROC
    
ENDMODULE