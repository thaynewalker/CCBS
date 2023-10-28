#include "mprop.h"
#include "FPUtil.h"
#include <iomanip>
static const std::array<std::pair<double, double>, 2> nc = {std::make_pair(CN_INFINITY, -CN_INFINITY), std::make_pair(CN_INFINITY, -CN_INFINITY)};

uint64_t hash(Node const &a, Node const &b, int size)
{
    return a.id + size*a.g + 0xffffffff * uint64_t(b.id + b.g*size);
}

uint64_t to_discrete(double v)
{
    return v / CN_PRECISION;
}

double from_discrete(uint64_t a)
{
    return double(a) * CN_PRECISION;
}

void MProp::joint_product(std::array<std::vector<Node>, 2> &v, NodePair const* parent, Map const& map, std::vector<NodePair> &s, NodePair const& goal)
{
    for(auto& id:ids[1])
    {
      id.clear();
    }
    s.reserve(v[0].size() * v[1].size());
    static std::vector<std::vector<std::array<std::pair<double,double>,2>>> unsafeTimes1;  // indexed by individual pos
    unsafeTimes1.resize(v[0].size());

    Node const* parentA(&parent->nodes[0]);
    while (parentA->parent && parentA->parent == v[0][0].parent)
    {
        parentA = parentA->parent;
    }

    Node const* parentB(&parent->nodes[1]);
    while (parentB->parent && parentB->parent == v[1][0].parent)
    {
        parentB = parentB->parent;
    }

    // First loop - find conflicts and wait times.
    auto sz1(v[0].size());
    auto sz2(v[1].size());
    unsigned i(0);
    for (;i < sz1;++i)
    {
        unsafeTimes1[i].resize(0);
        for (unsigned j(0); j < sz2; ++j)
        {
            /*if (fgreater(parentB->g, v[0][i].g) || fless(v[1][j].g, parentA->g))
            {
                unsafeTimes1[i].push_back(nc); // filler
                continue;
            }*/
            auto a_time(parentA->id == goal.nodes[0].id &&
                                v[0][i].id == goal.nodes[0].id
                            ? CN_INFINITY
                            : v[0][i].g);
            auto b_time(parentB->id == goal.nodes[1].id &&
                                v[1][j].id == goal.nodes[1].id
                            ? CN_INFINITY
                            : v[1][j].g);
            if (parent->feasible)
            {
                auto times(Util::conflict_time(parentA->i, parentA->j,
                                               v[0][i].i, v[0][i].j,
                                               parentA->g, a_time,
                                               parentB->i, parentB->j,
                                               v[1][j].i, v[1][j].j,
                                               parentB->g, b_time, precision));
                auto times2(Util::conflict_time(parentB->i, parentB->j,
                                                v[1][j].i, v[1][j].j,
                                                parentB->g, b_time,
                                                parentA->i, parentA->j,
                                                v[0][i].i, v[0][i].j,
                                                parentA->g, a_time, precision));
                std::cout << *parentA << " -> " << v[0][i] << " X "
                          << *parentB << " -> " << v[1][j]
                          << " -- " << times << times2 <<'\n';
                //times.first = -times2.second;
                //times2.first = -times.second;
                // If there is a conflict, add wait actions to avoid the conflict.
                if (false && times.first != CN_INFINITY)
                {
                    //  Add wait actions too
                    if(fleq(parentA->g, parent->nodes[1].g) && !this->conf_ivls_contains(times.second, parentA->id, 0))
                    {
                        auto a1(*parentA); // Wait at the parent
                        a1.interval = times;
                        a1.f += times.second-a1.g;
                        a1.g = times.second;
                        a1.parent = parentA;
                        a1.interval_id = conf_ivls[0][parentA->id].size();
                        conf_ivls[0][parentA->id].emplace_back(a1.g);
                        v[0].push_back(a1);
                    }
                    if(fleq(parentB->g, parent->nodes[0].g) && !this->conf_ivls_contains(times2.second, parentB->id, 1))
                    {
                        auto b1(*parentB); // Wait at the parent
                        b1.interval = times2;
                        b1.f += times2.second - b1.g;
                        b1.g = times2.second;
                        b1.parent = parentB;
                        b1.interval_id = conf_ivls[1][parentB->id].size();
                        conf_ivls[1][parentB->id].emplace_back(b1.g);
                        v[1].push_back(b1);
                    }
                }
                unsafeTimes1[i].push_back({{times,times2}});
                if (!this->conf_ivls_contains(a_time, v[0][i].id, 0))
                {
                    conf_ivls[0][v[0][i].id].emplace_back(a_time);
                }
                if (!this->conf_ivls_contains(b_time, v[1][j].id, 1))
                {
                    conf_ivls[1][v[1][j].id].emplace_back(b_time);
                }
                v[0][i].interval_id =(std::find(conf_ivls[0][v[0][i].id].begin(), conf_ivls[0][v[0][i].id].end(), a_time) - conf_ivls[0][v[0][i].id].begin());
                v[1][j].interval_id=(std::find(conf_ivls[1][v[1][j].id].begin(), conf_ivls[1][v[1][j].id].end(), b_time)-conf_ivls[1][v[1][j].id].begin());
            }
            else
            {
                v[0][i].interval_id=(std::find(conf_ivls[0][v[0][i].id].begin(), conf_ivls[0][v[0][i].id].end(), a_time) - conf_ivls[0][v[0][i].id].begin());
                v[1][j].interval_id=(std::find(conf_ivls[1][v[1][j].id].begin(), conf_ivls[1][v[1][j].id].end(), b_time)-conf_ivls[1][v[1][j].id].begin());
                // Use an offsetted unsafe time from the parent
                auto ut(parent->conflict_intervals);
                if(fleq(parentB->g, parentA->g))
                {
                    ut[0].first = v[0][i].g - parentA->g;
                    ut[0].second += v[0][i].g - parentA->g;
                }
                if(fgeq(parentB->g, parentA->g))
                {
                    ut[1].first += v[1][j].g - parentB->g;
                    ut[1].second += v[1][j].g - parentB->g;
                }
                unsafeTimes1[i].push_back(ut);
            }
        }
    }

    ids[0].resize(v[0].size());
    ids[1].resize(v[1].size());
    unsafeTimes1.reserve(v[0].size());
    i = 0;
    unsigned k(0);
    for (auto const &aa : v[0])
    {
        Node const *a(&aa);
        std::cout << a->id << " g" << a->g << '\n';
        ids[0][i].clear();
        unsigned j(0);
        for (auto const &bb : v[1])
        {
            if(i >= sz1 && j >= sz2){
                // No need to include newly generated wait actions.
                continue;
            }
            auto a_time(parentA->id == goal.nodes[0].id &&
                                v[0][i].id == goal.nodes[0].id
                            ? CN_INFINITY
                            : v[0][i].g);
            auto b_time(parentB->id == goal.nodes[1].id &&
                                v[1][j].id == goal.nodes[1].id
                            ? CN_INFINITY
                            : v[1][j].g);
            Node const *b(&bb);
            Node const *a_tmp(nullptr);
            Node const *a_parent_tmp(nullptr);
            Node const *b_parent_tmp(nullptr);
            if (fless(a_time, parentB->g))
            {
                // Backtrack b
                b = parentB;
                if (parentB->parent)
                {
                    b_parent_tmp = parentB;
                    parentB = parentB->parent;
                }
            }
            else if (fless(b_time, parentA->g))
            {
                // Backtrack a
                a_tmp = a;
                a = parentA;
                if (parentA->parent)
                {
                    a_parent_tmp = parentA;
                    parentA = parentA->parent;
                }
            }
            auto ut(nc);
            std::cout << "  " << b->id << " g" << b->g << '\n';
            if (unsafeTimes1.size() > i && unsafeTimes1[i].size() > j)
            {
                ut = unsafeTimes1[i][j];
            }
            else
            {
                if(unsafeTimes1.size() < v[0].size()){
                    unsafeTimes1.resize(unsafeTimes1.size()+1);
                }
                unsafeTimes1[i].resize(unsafeTimes1[i].size()+1);

                if (Util::check_conflict(parentB->i, parentB->j,
                                         b->i, b->j,
                                         parentB->g, b_time,
                                         parentA->i, parentA->j,
                                         a->i, a->j,
                                         parentA->g, a_time))
                {
                    // Reset parent pointers, since we are going to a new action now.
                    if (b_parent_tmp)
                    {
                        parentB = b_parent_tmp;
                    }
                    if (a_parent_tmp)
                    {
                        parentA = a_parent_tmp;
                    }
                    if (a_tmp)
                    {
                        a = a_tmp;
                    }
                        
                    // If it conflicts, skip this combination of actions;
                    // This is because a wait action made to avoid action x
                    // doesn't need to be paired with any other action.
                    // Add placeholder so we know this combo was skipped
                    unsafeTimes1[i][j] = {{{-1,-1},{-1,-1}}};
                    ++j;
                    continue;
                }
                unsafeTimes1[i][j] = {{{CN_INFINITY,-CN_INFINITY},{CN_INFINITY,-CN_INFINITY}}};
            }
            s.emplace_back(*a, *b, parent, ut, parent->feasible && fequal(ut[0].second, -CN_INFINITY));
            auto h(s.back().hash(map.get_size(), last_time, conf_ivls));
            auto it = visited.find(h);
            std::cout << s.back().nodes[0] << ' ' << s.back().nodes[1] << " hash=" << h << ' ' << s.back().feasible << '\n';
            if (it != visited.end())
            {
                if (it->second.second)
                {
                    // Closed
                    s.pop_back();
                    ++j;
                    if (b_parent_tmp)
                    {
                        parentB = b_parent_tmp;
                    }
                    if (a_parent_tmp)
                    {
                        parentA = a_parent_tmp;
                    }
                    if (a_tmp)
                    {
                        a = a_tmp;
                    }
                    continue;
                }
                else if (it->second.first - CN_EPSILON < s.back().g)
                {
                    // G-cost is too large
                    s.pop_back();
                    ++j;
                    if (b_parent_tmp)
                    {
                        parentB = b_parent_tmp;
                    }
                    if (a_parent_tmp)
                    {
                        parentA = a_parent_tmp;
                    }
                    if (a_tmp)
                    {
                        a = a_tmp;
                    }
                    continue;
                }
                else
                {
                    it->second.first = s.back().g;
                }
            }
            else
            {
                visited.emplace(h, std::make_pair(s.back().g, false));
            }
            ids[0][i].emplace(b->f, j);
            ids[1][j].emplace(a->f, i);

            ++j;
            ++k;

            if(fgreater(s.back().g, CN_INFINITY) && s.back().parent){
                s.back().g = std::min(s.back().parent->nodes[0].g + s.back().nodes[1].g,
                                      s.back().parent->nodes[1].g + s.back().nodes[0].g);
            }

            assert(s.size()==k);
            if (b_parent_tmp)
            {
                parentB = b_parent_tmp;
            }
            if (a_parent_tmp)
            {
                parentA = a_parent_tmp;
            }
            if (a_tmp)
            {
                a = a_tmp;
            }
        }
        ++i;
    }
    k = 0;
    for (unsigned i(0); i < 2; ++i) // Agent num
    {
        unsigned other(i?0:1);
        for (unsigned a(0); a < ids[i].size(); ++a) // Action num
        {
            std::cout << "agent[" << i << "] action["<<a<<"] " << v[i][a] << "\n";
            if (ids[i][a].empty())
            {
                std::cout << "Empty\n";
                continue;
            }
            unsigned minCost(INT_MAX);
            unsigned maxCost(0);
            unsigned minInclusive(INT_MAX);
            unsigned maxInclusive(0);
            // Get the current unsafe interval...
            unsigned index1(other?a:ids[1][a].front().second);
            unsigned index2(i?a:ids[0][a].front().second);
            // There is a bug here!
            double minTime(unsafeTimes1[index1][index2][i].first);  // seed with initial value
            double maxTime(unsafeTimes1[index1][index2][i].second);
            auto const& p(i?*parentB:*parentA);
            auto h(hash(p,v[i][a],map.get_size()));
            auto ivl(ivix[i].find(h));
            // This is a new interval
            if (ivl == ivix[i].end())
            {
                std::cout << "New interval " << h << '\n';
                auto const& ss(s[ids[i][a].front().second]);
                if(!ss.feasible)
                {
                    // Loop over all f-costs of opposing agent - record continuous intervals
                    auto totalMax(ids[i][a].back().first);
                    minCost = ids[i][a].front().first;
                    bool allconflicting(true);
                    for (auto const &id : ids[i][a])
                    {
                        if (id.first > minCost && minInclusive == INT_MAX)
                        {
                            minInclusive = minCost;
                            // std::cout << "new lower bound: " << minCost << "\n";
                        }
                        if (id.first > maxCost)
                        {
                            maxInclusive = maxCost;
                            // std::cout << "new upper bound: " << maxCost << "\n";
                        }
                        // NOTE: if f-cost increases too much, the interval goes to nothing.
                        // We need to try and preserve the interval per the upper f-cost
                        // Problem is, if the upper cost ever decreases, we can't retrieve
                        // the interval for the  lower cost... We'll see what happens.
                        if (!s[id.second].feasible)
                        {
                            // There are two cases:
                            // (1) the pair is infeasible due to a direct conflict
                            // (2) the pair is infeasible due to a propagated conflict
                            //
                            // Case 1: compute the unsafe interval (save if necessary)
                            // Case 2: The unsafe interval is carried forward from the parent
                            maxCost = id.first;
                            if (allconflicting) // If everything so far was conflicting...
                            {
                                minTime = std::max(unsafeTimes1[index1][index2][i].first, minTime);
                                maxTime = std::min(unsafeTimes1[index1][index2][i].second, maxTime);
                                int c = 3;
                            }
                        }
                        else
                        {
                            allconflicting = false;
                            break;
                        }
                        ++k;
                    }
                    if (allconflicting)
                    {
                        maxInclusive = maxCost;
                        if (minInclusive == INT_MAX)
                        {
                            minInclusive = minCost;
                        }
                        // std::cout << "new upper bound: " << maxCost << "\n";
                    }

                    // std::cout << "  Add interval["<<i<<"]: (" << minInclusive << "," << maxInclusive <<  ',' << totalMax <<  ',' << minTime <<  ',' << maxTime << "]\n";
                    std::array<double, 5> tmp = {maxInclusive, minInclusive, totalMax, minTime, maxTime};
                    std::cout << "  Add interval[" << i << "]: " << tmp << '\n';
                    ivix[i][h] = intervals[i].size();
                    intervals[i].emplace_back(tmp, Move(v[i][a].parent->g, v[i][a].g, v[i][a].parent->id, v[i][a].id));
                    std::cout << "  intervals[" << i << "]: " << intervals[i] << '\n';
                }
                else if (ss.nodes[i].g <= ss.nodes[other].g)
                {
                    std::cout << "  no interval\n";
                    ivix[i][h] = 0;
                }
                else{
                    std::cout << "  ignored\n";
                }
            }
            else if(ivl->second)
            {
              std::cout << "Adjust interval " << h << '\n';
              // have an existing interval
              // If this is no longer infeasible, (this action is reachable via another route)
              // we must remove the interval
              auto &val(intervals[i][ivl->second]);

              if (val.first[0] >= val.first[1])
              {
                minTime = std::max(minTime, val.first[3]);
                maxTime = std::min(maxTime, val.first[4]);
                //std::cout << "update " << val << "(" << i << ") because " << successors[i?0:1] << "\n";
                // Otherwise, we must narrow the interval of the constraint if needed
                unsigned totalMax(ids[i][a].back().first);
                minCost = std::min(val.first[1], ids[i][a].front().first);
                maxCost = minCost;
                bool allconflicting(true);
                for (auto const &id : ids[i][a])
                {
                  if (id.first > minCost && minInclusive == INT_MAX)
                  {
                    minInclusive = minCost;
                    //std::cout << "new lower bound: " << minCost << "\n";
                    maxInclusive = maxCost;
                    //std::cout << "new upper bound: " << maxCost << "\n";
                  }
                  if (id.first > maxCost)
                  {
                    maxInclusive = maxCost;
                    //std::cout << "new upper bound: " << maxCost << "\n";
                  }
                  if (!s[id.second].feasible)
                  {
                    maxCost = id.first;
                    if (allconflicting) // If everything so far was conflicting...
                    {
                      minTime = std::max(unsafeTimes1[index1][index2][i].first, minTime);
                      maxTime = std::min(unsafeTimes1[index1][index2][i].second, maxTime);
                    }
                  }
                  else
                  {
                    allconflicting = false;
                    break;
                  }
                  ++k;
                }
                if (allconflicting)
                {
                  maxInclusive = maxCost;
                  if (minInclusive == INT_MAX)
                  {
                    minInclusive = minCost;
                  }
                  //std::cout << "new upper bound: " << maxCost << "\n";
                }
                if (minInclusive < val.first[1])
                {
                  // Update min
                  //std::cout << "update lb of interval: " << successors[i][a] << "(" << minInclusive << "," << maxInclusive << "]\n";
                  val.first[1] = minInclusive;
                }
                //bool update(false);
                if (val.first[0] == val.first[2])
                {
                  if (maxInclusive > val.first[0])
                  {
                    //update = true;
                    val.first[0] = maxInclusive;
                  }
                  if (totalMax > val.first[2])
                  {
                    val.first[2] = totalMax;
                  }
                }
                if (maxInclusive < val.first[0] && maxInclusive != totalMax)
                {
                  //update = true;
                  //std::cout << "update ub of interval: " << successors[i][a] << "(" << minInclusive << "," << maxInclusive << "]\n";
                  val.first[0] = maxInclusive;
                }
                std::cout << "adjust " << val << " to ";
                val.first[3] = minTime;
                val.first[4] = maxTime;
                //if (update)
                //{
                std::cout << val << "\n";
                //std::cout << "update ub of interval: " << successors[i][a] << "(" << minInclusive << "," << maxInclusive << "]\n";
                //auto v(*val);
                //intervals[i].erase(val);
                //intervals[i].emplace(v.first, v.second);
                //}
              }
            }
            /*auto &val(intervals[i][ivl->second]);
            for (auto const &id : ids[i][a])
            {
                if(s[id.second].feasible){
                    val.first.add_safe(id.first, std::make_pair(p.g,p.g+CN_EPSILON*2.0));//s[id.second].nodes[i].g));
                }
                else
                {
                    val.first.add_unsafe(id.first, s[id.second].conflict_intervals[i]);
                }
            }*/
        }
    }
}

void MProp::joint_successors(NodePair const& node, Map const& map, std::vector<NodePair> &s, Heuristic const& h_values, NodePair const& goal)
{
    static std::array<std::vector<Node>,2> succs;
    succs[0].clear(); succs[1].clear();
    if (fleq(node.nodes[0].g, node.nodes[1].g) || goal.nodes[1].id == node.nodes[1].id)
    {
        // Waiting at goal
        if (node.nodes[0].parent && goal.nodes[0].id == node.nodes[0].id && goal.nodes[0].id == node.nodes[0].parent->id)
        {
            succs[0].push_back(node.nodes[0]);
        }
        else // Not waiting at goal
        {
            find_successors(node.nodes[0], map, succs[0], h_values, goal.nodes[0], 0);
        }
        /*if (goal.nodes[0].id == succs[0].back().id&&goal.nodes[0].id == node.nodes[0].id)
        {
            succs[0].back().g = CN_INFINITY-CN_EPSILON*2;
        }*/
    }
    else //if(goal.nodes[0].id != node.nodes[0].id)
    {
        succs[0].push_back(node.nodes[0]);
    }

    if(fleq(node.nodes[1].g, node.nodes[0].g) || (goal.nodes[0].id == node.nodes[0].id))// && fequal(node.nodes[1].g, CN_INFINITY-CN_EPSILON*2)))
    {
        if (node.nodes[1].parent && goal.nodes[1].id == node.nodes[1].id && goal.nodes[1].id == node.nodes[1].parent->id)
        {
            succs[1].push_back(node.nodes[1]);
        }
        else // Not waiting at goal
        {
            find_successors(node.nodes[1], map, succs[1], h_values, goal.nodes[1], 1);
        }
        /*if (goal.nodes[1].id == succs[1].back().id&&goal.nodes[1].id == node.nodes[1].id)
        {
            succs[1].back().g = CN_INFINITY-CN_EPSILON*2;
        }*/
    }
    else //if(goal.nodes[1].id != node.nodes[1].id)
    {
        succs[1].push_back(node.nodes[1]);
    }
    
    joint_product(succs, &node, map, s, goal);
}

void MProp::clear()
{
    open.clear();
    close.clear();
    for (int i(0); i < 2; ++i)
    {
        collision_intervals[i].clear();
        landmarks[i].clear();
        landmark_hcosts[i].clear();
        landmark_costs[i].clear();
        constraints[i].clear();
        conf_ivls[i].clear();
        ids[i].clear();
    }
    visited.clear();
    // Add dummy "nil" entry
    intervals[0].push_back({{0,CN_INFINITY,CN_INFINITY,0,0}, Move()});
    intervals[1].push_back({{0,CN_INFINITY,CN_INFINITY,0,0}, Move()});
    path.cost = -1;
}

void MProp::find_successors(Node const &curNode,
                            const Map &map, std::vector<Node> &succs,
                            Heuristic const &h_values,
                            Node const &goal,
                            int a) const
{
    signed landmark_index(landmarks[a].size()?0:-1); // -1 if no landmarks
    auto nodePtr(&curNode);
    Node currentGoal(goal);
    double extra_h(0);
    if (landmark_index > -1)
    {
        while (nodePtr)
        {
            // get the next landmark (if any)
            for (unsigned int i = 0; i < landmarks[a].size(); i++)
            {
                if (nodePtr->parent &&
                    nodePtr->parent->id == landmarks[a][i].id1 &&
                    nodePtr->id == landmarks[a][i].id2 &&
                    nodePtr->parent->g - CN_EPSILON < landmarks[a][i].t2 &&
                    landmarks[a][i].t1 - CN_EPSILON < nodePtr->parent->interval.second)
                {
                    landmark_index = i + 1;
                    break;
                }
            }
            nodePtr = nodePtr->parent;
        }
        if (landmark_index != -1 && landmark_index < int(landmarks[a].size()))
        {
            currentGoal = Node(landmarks[a][landmark_index].id1,
                               0, 0,
                               map.get_i(landmarks[a][landmark_index].id1),
                               map.get_j(landmarks[a][landmark_index].id1),
                               nullptr,
                               landmarks[a][landmark_index].t1,
                               landmarks[a][landmark_index].t2);
            extra_h = landmark_hcosts[a][landmark_index];
        }
    }
    // All h-costs are to the landmark, plus the "extra_h" (distance from landmark to final goal).
    // 1: Agent has not passed through a landmark at the right time yet:
    //   a. If agent reaches landmark location early, it is allowed to wait at the landmark (exactly the right amt of time)
    //   b. If agent reaches landmark location on time, it is allowed to perform any move.
    //   c. If agent reaches landmark location too late, this move is not allowed (prune it).
    // 2: Agent has passed through a landmark at the right time:
    //   a. Any move is allowed (including waiting, moving away or coming back).

    Node newNode;
    auto valid_moves = map.get_valid_moves(curNode.id);
    // Arrives at the goal, but too early.
    if (curNode.id == goal.id)
    {
        if (curNode.g + CN_EPSILON < currentGoal.interval.first)
        {
            valid_moves.emplace_back(curNode);
            valid_moves.back().interval = {curNode.g, currentGoal.interval.first};
        }
        // Add a wait action from now to the end.
        else if ((landmark_index == -1 || unsigned(landmark_index) > landmarks[a].size()) &&
                 curNode.g + CN_EPSILON < currentGoal.interval.second)
        {
            valid_moves.emplace_back(curNode);
            valid_moves.back().interval = {curNode.g, CN_INFINITY};
        }
    }
    for(auto const& move: valid_moves)
    {
        newNode.i = move.i;
        newNode.j = move.j;
        newNode.id = move.id;
        newNode.parent = &curNode;
        double cost = Util::distance(curNode, newNode);
        if(move.id == currentGoal.id){
            if(curNode.g + cost - CN_EPSILON > currentGoal.interval.second){
                continue; // Do not add this successor (it doesn't make the landmark in time
            }
        }
        newNode.g = curNode.g + cost;
        std::vector<std::pair<double, double>> tmp_intervals;
        auto colls_it = collision_intervals[a].find(newNode.id);
        if(colls_it != collision_intervals[a].end())
        {
            std::pair<double, double> interval = {0, CN_INFINITY};
            for(unsigned int i = 0; i < colls_it->second.size(); i++)
            {
                interval.second = colls_it->second[i].first;
                tmp_intervals.push_back(interval);
                interval.first = colls_it->second[i].second;
            }
            interval.second = CN_INFINITY;
            tmp_intervals.push_back(interval);
        }
        else if(curNode.id == goal.id && move.id == goal.id)
        {
            tmp_intervals.push_back(move.interval);
        }
        else
        {
            tmp_intervals.emplace_back(0, CN_INFINITY);
        }
        auto cons_it = constraints[a].find({curNode.id, newNode.id});
        int id(0);
        for(auto interval: tmp_intervals)
        {
            newNode.interval_id = id; // Needed for computing hash
            id++;
            if(interval.second < newNode.g)
            {
                continue;
            }
            if(interval.first > newNode.g)
            {
                newNode.g = interval.first;
            }
            if(cons_it != constraints[a].end())
            {
                for(unsigned int i = 0; i < cons_it->second.size(); i++)
                {
                    if(newNode.g - cost + CN_EPSILON > cons_it->second[i].t1 && newNode.g - cost < cons_it->second[i].t2)
                    {
                        newNode.g = cons_it->second[i].t2 + cost;
                    }
                }
            }
            newNode.interval = interval;
            if(newNode.g - cost > curNode.interval.second || newNode.g > newNode.interval.second)
            {
                continue;
            }
            if(currentGoal.id == agent[a].goal_id) //perfect heuristic is known
            {
                newNode.f = newNode.g + h_values.get_value(newNode.id, agent[a].id);
            }
            else
            {
                double h = sqrt(pow(currentGoal.i - newNode.i, 2) + pow(currentGoal.j - newNode.j, 2));
                for(unsigned int i = 0; i < h_values.get_size(); i++) // differential heuristic with pivots placed to agents goals
                {
                    h = std::max(h, fabs(h_values.get_value(newNode.id, i) - h_values.get_value(currentGoal.id, i)));
                }
                newNode.f = newNode.g + h + extra_h; // Distance to final goal
            }
            if (newNode.f - extra_h > currentGoal.interval.second || // past the landmark interval
                newNode.f > ub[a]) // Past the mutex_propagation cost limit
            {
                continue;
            }
            auto diff(newNode.g - curNode.g);
            if(fgreater(diff, cost))
            {
                // convert to wait action
                auto d(diff-cost);
                newNode.g = curNode.g + d;
                newNode.f = curNode.f;
                newNode.id = curNode.id;
                newNode.interval.first = curNode.g;
                newNode.interval.second = newNode.g;
                newNode.i = curNode.i;
                newNode.j = curNode.j;
                bool found(false);
                for(auto s:succs){
                    if (s.id == newNode.id &&
                        fequal(newNode.g, s.g))
                    {
                        found = true;
                        break;
                    }
                }
                if(found){
                    continue;
                }
            }
            succs.push_back(newNode);
        }
    }
}

NodePair MProp::find_min()
{
    NodePair min = *open.begin();
    open.erase(open.begin());
    return min;
}

void MProp::add_open(NodePair const& newNode)
{
    open.insert(newNode);
}

void MProp::reconstruct_path(NodePair const& curNode, std::array<Path,2>& path, Map const& map)
{
    for (unsigned i(0); i < 2; ++i)
    {
        path[i].cost = curNode.nodes[i].g;
        path[i].nodes.clear();
        path[i].nodes.reserve(int(path[i].cost + 1));
        path[i].nodes.push_back(curNode.nodes[i]);
        auto const *cur(curNode.nodes[i].parent);
        do
        {
            if (path[i].nodes.back() != *cur)
            {
                path[i].nodes.insert(path[i].nodes.begin(), *cur);
            }
            cur = cur->parent;

        } while (cur);
        if(fgreater(path[i].nodes[0].g, 0.0)){
            path[i].nodes.insert(path[i].nodes.begin(),path[i].nodes[0]);
            path[i].nodes.front().g = 0.0;
        }
    }
    for (unsigned int q(0); q < 2; q++)
    {
        auto sz(path[q].nodes.size());
        for (unsigned i(0); i < sz - 1; i++)
        {
            unsigned j(i + 1);
            if (fabs(path[q].nodes[j].g - path[q].nodes[i].g - Util::distance(path[q].nodes[j], path[q].nodes[i])) > CN_EPSILON)
            {
                Node add(path[q].nodes[i]);
                add.g = path[q].nodes[j].g - Util::distance(path[q].nodes[j], path[q].nodes[i]);
                path[q].nodes.emplace(path[q].nodes.begin() + j, add);
                ++sz;
            }
            /*auto h(hash(path[q].nodes[i], path[q].nodes[j], map.get_size()));
            auto ivl(ivix[q].find(h));
            // This is a new interval
            if (ivl != ivix[q].end())
            {
                auto &val(intervals[q][ivl->second]);
                val.first.add_safe(path[q ? 0 : 1].cost, std::make_pair(path[q].nodes[i].g, path[q].nodes[i].g + CN_EPSILON * 2.0));
            }*/
        }
    }
}

void MProp::add_collision_interval(int id, std::pair<double, double> interval, int a)
{
    if(collision_intervals[a].count(id) == 0)
        collision_intervals[a].insert({id, {interval}});
    else
        collision_intervals[a][id].push_back(interval);
    std::sort(collision_intervals[a][id].begin(), collision_intervals[a][id].end());
    for(unsigned int i = 0; i + 1 < collision_intervals[a][id].size(); i++)
        if(collision_intervals[a][id][i].second + CN_EPSILON > collision_intervals[a][id][i+1].first)
        {
            collision_intervals[a][id][i].second = collision_intervals[a][id][i+1].second;
            collision_intervals[a][id].erase(collision_intervals[a][id].begin() + i + 1);
            i--;
        }
}

bool MProp::conf_ivls_contains(double ivl, unsigned id, unsigned a) const
{
    auto ref(conf_ivls[a].find(id));
    if (ref == conf_ivls[a].end())
    {
        return false;
    }
    for (auto const &civl : ref->second)
    {
        if (fequal(ivl, civl))
        {
            return true;
        }
    }
    return false;
}

void MProp::add_move_constraint(Move const& move, int a)
{
    std::vector<Move> m_cons(0);
    if(constraints[a].count({move.id1, move.id2}) == 0)
    {
        constraints[a].insert({{move.id1, move.id2}, {move}});
    }
    else
    {
        m_cons = constraints[a].at({move.id1, move.id2});
        bool inserted(false);
        for(unsigned int i = 0; i < m_cons.size(); i++)
        {
            if(inserted)
                break;
            if(m_cons[i].t1 > move.t1)
            {
                if(m_cons[i].t1 < move.t2 + CN_EPSILON)
                {
                    m_cons[i].t1 = move.t1;
                    if(move.t2 + CN_EPSILON > m_cons[i].t2)
                        m_cons[i].t2 = move.t2;
                    inserted = true;
                    if(i != 0)
                        if(m_cons[i-1].t2 + CN_EPSILON > move.t1 && m_cons[i-1].t2 < move.t2 + CN_EPSILON)
                        {
                            m_cons[i-1].t2 = move.t2;
                            if(m_cons[i-1].t2 + CN_EPSILON > m_cons[i].t1 && m_cons[i-1].t2 < m_cons[i].t2 + CN_EPSILON)
                            {
                                m_cons[i-1].t2 = m_cons[i].t2;
                                m_cons.erase(m_cons.begin() + i);
                            }
                            inserted = true;
                        }
                }
                else
                {
                    if(i != 0)
                        if(m_cons[i-1].t2 + CN_EPSILON > move.t1 && m_cons[i-1].t2 < move.t2 + CN_EPSILON)
                        {
                            m_cons[i-1].t2 = move.t2;
                            inserted = true;
                            break;
                        }
                    m_cons.insert(m_cons.begin() + i, move);
                    inserted = true;
                }
            }
        }
        if(m_cons.back().t2 + CN_EPSILON > move.t1 && m_cons.back().t2 < move.t2 + CN_EPSILON)
            m_cons.back().t2 = move.t2;
        else if(!inserted)
            m_cons.push_back(move);
        constraints[a].at({move.id1, move.id2}) = m_cons;
    }
}

void MProp::make_constraints(std::list<Constraint> const& cons, int a)
{
    for(auto const& con : cons)
    {
        if(con.positive == false)
        {
            last_time = std::max(last_time, con.t2);
            if(con.id1 == con.id2) // wait constraint
            {
                add_collision_interval(con.id1, std::make_pair(con.t1, con.t2), a);
            }
            else
            {
                add_move_constraint(Move(con), a);
            }
        }
        else
        {
            bool inserted = false;
            for(unsigned int i = 0; i < landmarks[a].size(); i++)
                if(landmarks[a][i].t1 > con.t1)
                {
                    landmarks[a].insert(landmarks[a].begin() + i, Move(con.t1, con.t2, con.id1, con.id2));
                    inserted = true;
                    break;
                }
            if(!inserted)
                landmarks[a].emplace_back(con.t1, con.t2, con.id1, con.id2);
        }
    }
}

void MProp::set_landmark_hcosts(sPath const &p, Map const& map, int a)
{
    landmark_hcosts[a].resize(landmarks[a].size());
    landmark_costs[a].resize(landmarks[a].size());
    // Use the path to determine the landmark h-costs.
    for (unsigned i(0); i < landmarks[a].size(); ++i)
    {
        for (auto const &node : p.nodes)
        {
            if (landmarks[a][i].id1 == node.id &&
                fleq(landmarks[a][i].t1, node.g) &&
                fgeq(landmarks[a][i].t2, node.g))
            {
                // Question: can we do the differential from node.g? Or must it be from landmark.t2?
                landmark_hcosts[a][i] = p.nodes.back().g - landmarks[a][i].t2;
            }
        }
        landmark_costs[a][i] = sqrt(pow(map.get_i(landmarks[a][i].id1) - map.get_i(landmarks[a][i].id2), 2) + pow(map.get_j(landmarks[a][i].id1) - map.get_j(landmarks[a][i].id2), 2));
    }
}

void MProp::pairwise_constraint_search(Agent const &agent1,
                                       Agent const &agent2,
                                       Map const &map,
                                       std::list<Constraint> const &cons1,
                                       std::list<Constraint> const &cons2,
                                       sPath const &path1,
                                       sPath const &path2,
                                       double ub1, // Maximum cost bound for a1
                                       double ub2, // ''  ''  a2
                                       Heuristic &h_values,
                                       double prec,
                                       std::array<std::list<Constraint>,2>& new_constraints)
{
    last_time = 0;
    precision = prec;
    this->clear();
    this->agent = {{agent1, agent2}};
    make_constraints(cons1, 0);
    make_constraints(cons2, 1);
    set_landmark_hcosts(path1, map, 0);
    set_landmark_hcosts(path2, map, 1);
    NodePair s(Node(agent1.start_id, path1.cost, 0, agent1.start_i, agent1.start_j, nullptr, 0, CN_INFINITY),
               Node(agent2.start_id, path2.cost, 0, agent2.start_i, agent2.start_j, nullptr, 0, CN_INFINITY),
               nullptr);
    ub[0] = path1.cost;
    ub[1] = path2.cost;
    conf_ivls[0][agent1.start_id].push_back(0);
    conf_ivls[1][agent2.start_id].push_back(0);
    visited.emplace(s.hash(map.get_size(), last_time, conf_ivls), std::make_pair(s.g, false));
    add_open(s);
    NodePair goal(Node(agent1.goal_id, 0, 0, agent1.goal_i, agent1.goal_j, nullptr, 0, CN_INFINITY),
                  Node(agent2.goal_id, 0, 0, agent2.goal_i, agent2.goal_j, nullptr, 0, CN_INFINITY));
    static std::vector<std::array<Path, 2>> paths;
    paths.clear();

    double firstcost(CN_INFINITY);

    while (open.size())
    {
        auto curNode(find_min());
        std::cout << "Expand: (" << curNode.nodes[0].id
                  << ',' << curNode.nodes[1].id << ")["
                  << curNode.nodes[0].g << '+'
                  << curNode.nodes[1].g << '='
                  << curNode.g << "], ["
                  << curNode.nodes[0].f << '+'
                  << curNode.nodes[1].f << '='
                  << curNode.f << "] "
                  << curNode.nodes[0].interval << ' '
                  << curNode.nodes[1].interval << 'feasible='
                  << curNode.feasible << ", ("
                  << goal.nodes[0].id
                  << ',' << goal.nodes[1].id << ")\n";
        auto v = visited.find(curNode.hash(map.get_size(), last_time, conf_ivls));
        if (v->second.second)
            continue;
        v->second.second = true;
        // auto parent(&close.emplace(curNode.hash(map.get_size()), curNode).first->second);
        auto parent_hash = curNode.hash(map.get_size(), last_time, conf_ivls);
        close.emplace(parent_hash, curNode);
        if (curNode.id == goal.id)
        {
            if (curNode.nodes[0].g - CN_EPSILON < goal.nodes[0].interval.second &&
                goal.nodes[0].interval.first - CN_EPSILON < curNode.nodes[0].interval.second &&
                curNode.nodes[1].g - CN_EPSILON < goal.nodes[1].interval.second &&
                goal.nodes[1].interval.first - CN_EPSILON < curNode.nodes[1].interval.second)
            {
                if (curNode.feasible)
                { // conflict-free path
                    if (fgreater(curNode.g, firstcost))
                    { // Finished the plateau
                        break;
                    }
                    paths.push_back(std::array<Path, 2>());
                    reconstruct_path(curNode, paths.back(), map);
                    if (paths.back()[0].nodes.back().g < goal.nodes[0].interval.first)
                    { // Add wait action
                        curNode.nodes[0].g = goal.nodes[0].interval.first;
                        paths.back()[0].nodes.push_back(curNode.nodes[0]);
                    }
                    if (paths.back()[1].nodes.back().g < goal.nodes[1].interval.first)
                    { // Add wait action
                        curNode.nodes[1].g = goal.nodes[1].interval.first;
                        paths.back()[1].nodes.push_back(curNode.nodes[1]);
                    }
                    paths.back()[0].cost = curNode.nodes[0].g;
                    paths.back()[1].cost = curNode.nodes[1].g;
                    /*bool duplicate(false);
                    for (unsigned i(0); i < paths.size() - 1; ++i)
                    {
                        if (fequal(paths[i][0].cost, paths.back()[0].cost) &&
                            fequal(paths[i][1].cost, paths.back()[1].cost))
                        {
                            duplicate = true;
                            break;
                        }
                    }
                    if(duplicate)*/
                    curNode.g = curNode.nodes[0].g + curNode.nodes[1].g;
                    if (firstcost == CN_INFINITY)
                    {
                        firstcost = curNode.g;
                    }
                }
                else
                {
                    NodePair const *cur(&curNode);
                    while (true)
                    {
                        if (cur->feasible || cur->parent == nullptr)
                        {
                            break;
                        }

                        Node const *parentA(cur->nodes[0].parent);
                        while (parentA->parent && parentA->parent == cur->nodes[0].parent)
                        {
                            parentA = parentA->parent;
                        }
                        auto h(hash(*parentA, cur->nodes[0], map.get_size()));
                        validivls[0].insert(h);

                        Node const *parentB(cur->nodes[1].parent);
                        while (parentB->parent && parentB->parent == cur->nodes[1].parent)
                        {
                            parentB = parentB->parent;
                        }
                        h = hash(*parentB, cur->nodes[1], map.get_size());
                        validivls[1].insert(h);
                        cur = cur->parent;
                    }
                }
                continue;
            }
        }
        static std::vector<NodePair> succ;
        succ.clear();
        auto cItr(close.find(parent_hash));
        assert(cItr != close.end());
        auto const &closed_node(cItr->second);
        joint_successors(closed_node, map, succ, h_values, goal);
        for (auto const &s : succ)
        {
            // Only push nodes that come in under the upper bound.
            if (fleq(s.nodes[0].f, ub1) && fleq(s.nodes[1].f, ub2))
            {
                std::cout << "  successor: (" << s.nodes[0].id
                          << ',' << s.nodes[1].id << ")["
                          << s.nodes[0].g << '+'
                          << s.nodes[1].g << '='
                          << s.g << "], ["
                          << s.nodes[0].f << '+'
                          << s.nodes[1].f << '='
                          << s.f << "]"
                          << s.nodes[0].interval << ' '
                          << s.nodes[1].interval << ' '
                          << "feasible=" << s.feasible << "\n";
                add_open(s);
            }
            else{
                std::cout << "  prune: (" << s.nodes[0].id
                          << ',' << s.nodes[1].id << ")["
                          << s.nodes[0].g << '+'
                          << s.nodes[1].g << '='
                          << s.g << "], ["
                          << s.nodes[0].f << '+'
                          << s.nodes[1].f << '='
                          << s.f << "] " << s.feasible << "\n";
            }
        }
    }
    /*if(paths.empty()){
        return;
    }*/

    //std::array<std::deque<std::pair<std::array<double, 3>, Move>>, 2> good;
    decltype(intervals) good;
    std::array<double, 2> ub = {CN_INFINITY, CN_INFINITY};
    for (auto const &path_pair : paths)
    {
        ub[0] = std::min(ub[1], path_pair[0].cost);
        ub[1] = std::min(ub[0], path_pair[1].cost);
    }
    for (unsigned i(0); i < 2; ++i)
    {
        //unsigned other(i ? 0 : 1);
        for (auto const &ix : validivls[i])
        {
          auto ivl(ivix[i][ix]);
          if (ivl)
          {
            auto j(intervals[i][ivl]);
            //assert(GetHash(j.second) == ix);
            if (j.first[0] <= j.first[2] &&
                j.first[1] <= j.first[0])/* &&
                j.first[0] >= lb[other])*/
            {
              //j.first[0] = std::min((unsigned)lb[i],j.first[0]);
              //std::cout << " included:" << GetHash(j.second) << "\n";
              good[i].push_back(j);
            }
            //else
            //{
            //std::cout << "Pruning " << j << "\n";
            //}
          }
           
        }
    }
    for (unsigned k(0); k < 2; ++k)
    {
        for (auto const &act : good[k])
        {
            new_constraints[k].emplace_back(agent[k].id, act.first[3], act.first[4], act.second.id1, act.second.id2);
            std::cout << new_constraints[k].back() << "\n";
        }
    }
}
/* Note about pre-processing...
   0. Look at all edges (id by vertices - direction matters, but not time) in the entire map. For ones that have a possible conflict:
   1. Note the delay time for each agent to avoid conflict -- assuming they start motion simultaneously
      i. For edge/wait action pairs, record the distance along edge until contact with the waiter. (conflict ivl is this distance plus actual wait time.)
   2. During search, make note of all start times used by agents for each edge.
   3. Compute the Cartesian product of all pairs of edges and their times which have possible conflict.
   4. Create a union of unsafe times per edge using (1.). These are not time-relative anymore - different from result of 1.
   5. Subtract the union of safe times per edge. Tricky part - compute the safe interval for any that do not overlap...
      i. If two actions have an unsafe interval, the safe interval could be before and after that interval? It may naturally occur inbetween the result of (4.)?
      ii. But there are cases where an action looks safe, but can never lead to a goal, thus can be considered unsafe/worthless.
          This can be exploited by only allowing safe actions that are backwards-reachable from the (feasible) goal.
      iii. Question: If we find a safe action using backward propagation - we can guarantee all safely reachable vertices will be found,
           but what about safely reachable edges/actions? If I find a safe action this way, maybe it falls into a safe interval for
           that action?
    
    All pairs of actions taken are an instantiation of (1.) but now have concrete start times - assume other agent is fixed.
    Pairs of actions that are "safe"; assume the other agent's time is fixed, add delay or early movement until becomes unsafe (be careful of going to infinity).

    Recap:
    1. reprocess all edge pairs, edge/vertex pairs and vertex pairs - record unsafe intervals.
    2. Run pairwise search until end of first plateau:
       i. record all pairs of actions taken. If unsafe, record unsafe interval. If safe, record safe interval, up to the length of the edge.
    3. Take union of all unsafe intervals up to the opposing agent's f-cost.
    4. Select safe actions that are reachable from a feasible solution.
    5. Subtract union of safe intervals from union of unsafe intervals.
*/
