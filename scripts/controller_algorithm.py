import random

def decide(snapshot):
    MIN_GREEN = snapshot['params']['MIN_GREEN']
    MAX_GREEN = snapshot['params']['MAX_GREEN']
    YELLOW_TIME = snapshot['params']['YELLOW_TIME']
    ALL_RED = snapshot['params']['ALL_RED']
    DECISION_INTERVAL = snapshot['params']['DECISION_INTERVAL']
    STARVATION_LIMIT = snapshot['params']['STARVATION_LIMIT']
    # we will use default keep current for tiebreaks
    
    # check for any starvation and take the longest one
    starv_priority = None
    max_starvation = STARVATION_LIMIT
    must_switch = snapshot['must_switch']

    sides = snapshot["sides"]
    for side in sides: # side is either N, S, E, W
        last_green = sides[side]["time_since_green"]
        last_left_green = sides[side]["time_since_left_green"]
        through_queue = sides[side]['through_queue']
        left_queue = sides[side]['left_queue']
        
        if last_green >= STARVATION_LIMIT and last_green > max_starvation and through_queue > 0:
            max_starvation = last_green
            if side == 'N' or side == 'S':
                starv_priority = 'NS'
            else:
                starv_priority = 'EW'
        if last_left_green >= STARVATION_LIMIT and last_left_green > max_starvation and left_queue > 0:
            max_starvation = last_left_green
            if side == 'N' or side == 'S':
                starv_priority = 'NS_LEFT'
            else:
                starv_priority = 'EW_LEFT'

    if starv_priority:
        return starv_priority

    # no starvation, so calculate simple demand score for all sides
    # we will choose weighted average of queue length, total wait, max wait
    QUEUE_WEIGHT = 0.6
    TOTAL_WAIT = 0.1
    MAX_WAIT = 0.3

    demand_scores = {'NS': 0, 'NS_LEFT': 0, 'EW': 0, 'EW_LEFT': 0}
    for side in sides:
        through_queue = sides[side]['through_queue']
        left_queue = sides[side]['left_queue']
        total_wait = sides[side]['total_wait']
        max_wait = sides[side]['max_wait']
        left_max_wait = sides[side]['left_max_wait']

        through_score = QUEUE_WEIGHT * through_queue + TOTAL_WAIT * total_wait + MAX_WAIT * max_wait
        left_score = QUEUE_WEIGHT * left_queue + TOTAL_WAIT * total_wait + MAX_WAIT * left_max_wait

        if side == 'N' or side == 'S':
            demand_scores['NS'] += through_score
            demand_scores['NS_LEFT'] += left_score
        else:
            demand_scores['EW'] += through_score
            demand_scores['EW_LEFT'] += left_score

    current_phase = snapshot['current_phase']
    possible_choices = []
    # check for ties, or if we must switch

    if must_switch:
        del demand_scores[current_phase]

    max_demand_score = max(demand_scores.values())
    for direction in demand_scores:
        if demand_scores[direction] == max_demand_score:
            possible_choices.append(direction)

    # using default tie-break
    if current_phase in possible_choices:
        return current_phase
    return random.choice(possible_choices)
	
