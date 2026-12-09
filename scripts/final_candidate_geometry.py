"""Geometry comparison only; simulator reference is never a planner input."""
def compare_geometry(observed,reference,tolerance=1.):
    results=[]
    for candidate in observed:
        options=[]
        for box in reference:
            errors={name:abs(candidate[name]-box[name]) for name in ('s_start','s_end','lateral_gap')}
            options.append((max(errors.values()),box['id'],errors))
        options.sort(key=lambda value:value[0])
        if not options:
            results.append(dict(candidate_id=candidate['id'],reference_id=None,within_1m=None));continue
        error,identity,errors=options[0]
        ambiguous=len(options)>1 and abs(options[1][0]-error)<.05
        results.append(dict(candidate_id=candidate['id'],reference_id=identity,errors_m=errors,
                            ambiguous_reference=ambiguous,within_1m=error<=tolerance if not ambiguous else None))
    return results
