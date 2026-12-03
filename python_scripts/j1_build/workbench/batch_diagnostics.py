"""Count-only accounting of unfilled batch slots; no per-source log spam."""


def batch_accounting(parameters, generation, rules, accepted):
    requested = parameters.count
    eligible = generation["eligible_sources"]
    selected = generation["selected_sources"]
    reasons = []
    def add(count, reason):
        if count:
            reasons.append(dict(count=int(count), reason=reason))
    add(max(0, requested - eligible), "insufficient eligible contour samples")
    spacing = (f"width-field source spacing (widths/2 minus {parameters.overlap_mm:g} mm overlap)"
               if parameters.width_mode == "field" else f"contour source separation ({parameters.source_separation_mm:g} mm)")
    add(max(0, min(requested, eligible) - selected), spacing)
    if generation["walk_rejected"]:
        from lib_scalar.agent_walk import AgentWalkConfig
        threshold = AgentWalkConfig(target_distance=parameters.walk_distance_mm * .001).final_min_phi * 1000
        add(generation["walk_rejected"], f"gradient_walk final phi below {threshold:g} mm")
    endpoint_limit = (f"width-dependent, overlap {parameters.overlap_mm:g} mm" if parameters.width_mode == "field"
                      else f"minimum {parameters.endpoint_separation_mm:g} mm")
    add(rules.get("endpoint_spacing_removed", 0), f"3D endpoint spacing after target displacement ({endpoint_limit})")
    collision = rules.get("collision", {})
    add(collision.get("rejected", 0), "collision search exhausted (including enabled neighbor retries)")
    add(collision.get("endpoint_spacing_removed_after_search", 0), f"3D endpoint spacing after collision search ({endpoint_limit})")
    return dict(requested=int(requested), generated=int(generation["generated"]),
                selected_sources=int(selected), eligible_sources=int(eligible), accepted=int(accepted),
                unfilled=int(requested - accepted), reasons=reasons)


def shortfall_message(accounting):
    if not accounting["unfilled"]:
        return None
    reasons = "; ".join(f"{item['count']} × {item['reason']}" for item in accounting["reasons"])
    return (f"Batch shortfall · requested {accounting['requested']} → generated {accounting['generated']} "
            f"→ accepted {accounting['accepted']} · {reasons}")
