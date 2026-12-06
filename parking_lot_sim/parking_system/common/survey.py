"""Survey blockage records shared by motion planning and mapping."""


def active_survey_blockages(survey_blockages, now, conflict_ttl_s=35.0, transient_ttl_s=15.0):
    if now is None:
        return list(survey_blockages)
    active = []
    for entry in survey_blockages:
        if len(entry) < 3:
            active.append(entry)
            continue
        _, conflict, stamp = entry
        ttl = conflict_ttl_s if conflict is not None else transient_ttl_s
        if now-stamp < ttl:
            active.append(entry)
    return active
