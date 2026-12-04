"""Independent SDK collision acceptance, with unchanged floors/tolerances."""
import time
import numpy as np
_sdk_checker = None
_sdk_solver = None
_rest_checker = None

def sdk_validate(solver, path, deadline=None, *, sweep_margin=None):
    global _sdk_checker, _sdk_solver
    if solver is None:
        return
    import jax
    import jax.numpy as jnp
    from preparation_kinematics import ClearanceError
    if _sdk_checker is None or _sdk_solver is not solver:
        from almond_axol.kinematics.model import collision_cost_params
        floors, _ = collision_cost_params(solver.robot, solver.robot_coll, .025)
        floors = np.minimum(floors, np.asarray(
            solver.robot_coll.compute_self_collision_distance(solver.robot, jnp.zeros(14))))
        check = jax.jit(jax.vmap(
            lambda q: solver.robot_coll.compute_self_collision_distance(solver.robot, q)))
        _sdk_checker, _sdk_solver = (floors, check), solver
    floors, check = _sdk_checker
    for offset in range(0, len(path), 128):
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError("Preparation SDK validation exceeded the search budget")
        rows = np.array([solver.to_pyroki_order(q) for q in path[offset:offset + 128]])
        count = len(rows)
        rows = np.pad(rows, ((0, 128-count), (0, 0)), mode="edge")
        distances = np.asarray(check(jnp.asarray(rows)))[:count]
        if not np.isfinite(distances).all():
            raise ClearanceError("SDK collision data", f"Non-finite distance near sample {offset}")
        margin=0. if sweep_margin is None else sweep_margin[offset:offset+count,None]
        invalid = np.argwhere(distances < floors - .001 + margin)
        if len(invalid):
            frame, pair = map(int, invalid[0])
            collision = solver.robot_coll
            first, second = collision.active_idx_i[pair], collision.active_idx_j[pair]
            mapping = getattr(collision, "_geom_to_link_idx", None)
            if mapping is not None:
                first, second = mapping[first], mapping[second]
            a = collision.link_names[int(first)]
            b = collision.link_names[int(second)]
            raise ClearanceError(
                "SDK body clearance",
                f"{a}/{b} at sample {offset+frame}: {distances[frame,pair]*1000:.3f} mm; "
                f"requires {((floors[pair]-.001)+(0. if sweep_margin is None else sweep_margin[offset+frame]))*1000:.3f} mm")


def sdk_validate_rest(solver,path):
    if solver is None:return
    global _rest_checker
    import jax
    import jax.numpy as jnp
    from almond_axol.kinematics.model import collision_cost_params
    from arm_validation import validate_rest_clearance
    if _rest_checker is None or _rest_checker[0] is not solver:
        floors,_=collision_cost_params(solver.robot,solver.robot_coll,.025)
        floors=np.minimum(np.asarray(floors),np.asarray(solver.robot_coll.compute_self_collision_distance(solver.robot,jnp.zeros(14))))-.001
        check=jax.jit(jax.vmap(lambda q:solver.robot_coll.compute_self_collision_distance(solver.robot,q)))
        _rest_checker=(solver,floors,check)
    _,floors,check=_rest_checker
    initial=None;recovering=None
    for offset in range(0,len(path),128):
        rows=np.asarray([solver.to_pyroki_order(q) for q in path[offset:offset+128]])
        count=len(rows)
        rows=np.pad(rows,((0,128-count),(0,0)),mode='edge')
        distances=np.asarray(check(jnp.asarray(rows)))[:count]
        if initial is None:
            initial=distances[0].copy();recovering=initial<floors
        validate_rest_clearance(distances,floors,initial,recovering,final=offset+count==len(path))
