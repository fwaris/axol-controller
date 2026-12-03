"""Explicit Set pose scene exception. Robot limits and execution guards remain active."""

POLICY = "set_pose_scene_override_v3"
DESTINATIONS = ("vr_ready", "table_ready", "table_ready_splayed")
PROFILES = ("preparation_default_vr", "preparation_default_table", "preparation_default_table_splayed")


def source(message):
    marker = message.get("pose_scene_override_policy")
    if marker is None:
        return message
    if (marker != POLICY or message.get("kind") not in ("task_operator_preview", "task_operator_pose")
            or message.get("destination") not in DESTINATIONS):
        raise ValueError("Scene override is only available for explicit VR ready or Table ready")
    if message.get("reduced_margin") is True:
        raise ValueError("Scene override cannot reuse a previous margin review")
    # Override applies to the route, not the requested splayed endpoint.
    # Derive the endpoint height only from the validated scene setting.
    from tip_height import height_floor
    from preparation_geometry import uses_table_goal
    goal_height = height_floor(message) if uses_table_goal(message["destination"]) else None
    result = dict(message, minimum_tip_height=None, table_mode="model_led", workspace=None,
                  pose_depth_version=0, pose_depth_observation=False, pose_retraction_policy=None)
    result.pop("table_ready_goal_height", None)
    if goal_height is not None:
        result["table_ready_goal_height"] = goal_height
    return result


def validate_action(action):
    marker = action.get("pose_scene_override_policy")
    if marker is None:
        return False
    from preparation_geometry import uses_table_goal
    if (marker != POLICY or action.get("kind") not in PROFILES
            or action.get("operator_direct") is not True
            or any(action.get(name) is not None for name in
                   ("minimum_tip_height", "workspace", "pose_depth_grid", "pose_retraction_policy", "raised_ready_policy"))
            or (action.get("table_ready_goal_height") is not None and not uses_table_goal(DESTINATIONS[PROFILES.index(action["kind"])]))):
        raise ValueError("Scene override requires an explicit default pose without estimated-scene constraints")
    return True


def validate_plan(action, plan, context):
    if not isinstance(plan, dict):
        raise ValueError("Invalid app pose plan")
    enabled = validate_action(action)
    marker = POLICY if enabled else None
    if plan.get("pose_scene_override_policy") != marker:
        raise ValueError("Set pose scene override binding mismatch")
    if enabled:
        if plan.get("preparation_preview", {}).get("pose_scene_override_policy") != marker:
            raise ValueError("Set pose preview scene override binding mismatch")
        threshold = context.get("default_contact_threshold", 0)
        if not threshold > 0 or plan.get("rest_contact_threshold") != threshold:
            raise ValueError("Set pose override contact guard mismatch")


def route_constraints(action, limits, minimum_grippers):
    """Keep mechanical floor/side/rear checks; omit inferred scene entry limits."""
    if not validate_action(action):
        return limits, minimum_grippers
    return dict(limits, forward=float("inf")), None
