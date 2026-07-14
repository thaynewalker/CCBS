#include "cbs.h"
#include "PrintUtils.h"
#include "FPUtil.h"
#include "mprop.h"
#include <numeric>
#include <deque>

bool CBS::init_root(const Map &map, const Task &task)
{
    CBS_Node root;
    tree.set_focal_weight(config.focal_weight);
    sPath path;
    for(int i = 0; i < int(task.get_agents_size()); i++)
    {
        Agent agent = task.get_agent(i);
        path = planner.find_path(agent, map, {}, {}, h_values, CN_INFINITY);
        if(path.cost < 0)
            return false;
        root.paths.push_back(path);
        root.cost += path.cost;
    }
    root.low_level_expanded = 0;
    root.parent = nullptr;
    root.id = 1;
    root.id_str = "^";
    auto conflicts = get_all_conflicts(root.paths, -1);
    root.conflicts_num = conflicts.size();

    for(auto conflict: conflicts)
        if(!config.use_cardinal)
            root.conflicts.push_back(conflict);
        else
        {
            std::array<std::list<Constraint>,2> constraints;
            get_split_constraints(conflict.agent1, conflict.move1, conflict.agent2, conflict.move2, constraints);
            auto pathA = planner.find_path(task.get_agent(conflict.agent1), map, constraints[0], {}, h_values, CN_INFINITY);
            auto pathB = planner.find_path(task.get_agent(conflict.agent2), map, constraints[1], {}, h_values, CN_INFINITY);
            //conflict.path1 = pathA;
            //conflict.path2 = pathB;
            if(pathA.cost > root.paths[conflict.agent1].cost && pathB.cost > root.paths[conflict.agent2].cost)
            {
                conflict.overcost = std::min(pathA.cost - root.paths[conflict.agent1].cost, pathB.cost - root.paths[conflict.agent2].cost);
                root.cardinal_conflicts.push_back(conflict);
            }
            else if(pathA.cost > root.paths[conflict.agent1].cost || pathB.cost > root.paths[conflict.agent2].cost)
                root.semicard_conflicts.push_back(conflict);
            else
                root.conflicts.push_back(conflict);
        }
    solution.init_cost = root.cost;
    tree.add_node(root);
    return true;
}

std::pair<double,double> CBS::conflict_time(Move move1, Move move2) const
{
    double m1t1(move1.t1), m1t2(move1.t2), m2t1(move2.t1), m2t2(move2.t2);
    double m1i1(map->get_i(move1.id1)), m1i2(map->get_i(move1.id2)), m1j1(map->get_j(move1.id1)), m1j2(map->get_j(move1.id2));
    double m2i1(map->get_i(move2.id1)), m2i2(map->get_i(move2.id2)), m2j1(map->get_j(move2.id1)), m2j2(map->get_j(move2.id2));
    return Util::conflict_time(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2, config.precision);
}

bool CBS::check_conflict(Move const& move1, Move const& move2) const
{
    double m1t1(move1.t1), m1t2(move1.t2), m2t1(move2.t1), m2t2(move2.t2);
    double m1i1(map->get_i(move1.id1)), m1i2(map->get_i(move1.id2)), m1j1(map->get_j(move1.id1)), m1j2(map->get_j(move1.id2));
    double m2i1(map->get_i(move2.id1)), m2i2(map->get_i(move2.id2)), m2j1(map->get_j(move2.id1)), m2j2(map->get_j(move2.id2));
    return Util::check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2);
}

Constraint CBS::get_wait_constraint(int agent, Move const& move1, Move const& move2) const
{
    double radius = 2*config.agent_size;
    double i0(map->get_i(move2.id1)), j0(map->get_j(move2.id1)), i1(map->get_i(move2.id2)), j1(map->get_j(move2.id2)), i2(map->get_i(move1.id1)), j2(map->get_j(move1.id1));
    std::pair<double,double> interval;
    Point point(i2,j2), p0(i0,j0), p1(i1,j1);
    int cls = point.classify(p0, p1);
    double dist = fabs((i0 - i1)*j2 + (j1 - j0)*i2 + (j0*i1 - i0*j1))/Util::distance(i0, j0, i1, j1);
    double da = (i0 - i2)*(i0 - i2) + (j0 - j2)*(j0 - j2);
    double db = (i1 - i2)*(i1 - i2) + (j1 - j2)*(j1 - j2);
    double size = sqrt(radius*radius - dist*dist);
    if(cls == 3)
    {
        double ha = sqrt(da - dist * dist);
        interval.first = move2.t1;
        interval.second = move2.t1 + (size - ha);
    }
    else if(cls == 4)
    {
        interval.first = move2.t2 - size + sqrt(db - dist*dist);
        interval.second = move2.t2;
    }
    else if(da < radius*radius)
    {
        if(db < radius*radius)
        {
            interval.first = move2.t1;
            interval.second = move2.t2;
        }
        else
        {
            double hb = sqrt(db - dist*dist);
            interval.first = move2.t1;
            interval.second = move2.t2 - hb + size;
        }
    }
    else
    {
        double ha = sqrt(da - dist * dist);
        if(db < radius*radius)
        {
            interval.first = move2.t1 + ha - size;
            interval.second = move2.t2;
        }
        else
        {
            interval.first = move2.t1 + ha - size;
            interval.second = move2.t1 + ha + size;
        }
    }
    return Constraint(agent, interval.first, interval.second, move1.id1, move1.id2);
}

double CBS::get_hl_heuristic(const std::list<Conflict> &conflicts)
{
    if(conflicts.empty() || config.hlh_type == 0)
        return 0;
    else if (config.hlh_type == 1)
    {
        optimization::Simplex simplex("simplex");
        std::map<int, int> colliding_agents;
        for(auto c: conflicts)
        {
            colliding_agents.insert({c.agent1, colliding_agents.size()});
            colliding_agents.insert({c.agent2, colliding_agents.size()});
        }

        pilal::Matrix coefficients(conflicts.size(), colliding_agents.size(), 0);
        std::vector<double> overcosts(conflicts.size());
        int i(0);
        for(auto c:conflicts)
        {
            coefficients.at(i, colliding_agents.at(c.agent1)) = 1;
            coefficients.at(i, colliding_agents.at(c.agent2)) = 1;
            overcosts[i] = c.overcost;
            i++;
        }
        simplex.set_problem(coefficients, overcosts);
        simplex.solve();
        return simplex.get_solution();
    }
    else
    {
        double h_value(0);
        std::vector<std::tuple<double, int, int>> values;
        values.reserve(conflicts.size());
        std::set<int> used;
        for(auto c:conflicts)
            values.push_back(std::make_tuple(c.overcost, c.agent1, c.agent2));
        std::sort(values.begin(), values.end(), std::greater<std::tuple<double, int, int>>());
        for(auto v: values)
        {
            if(used.find(get<1>(v)) != used.end() || used.find(get<2>(v)) != used.end())
                continue;
            h_value += get<0>(v);
            used.insert(get<1>(v));
            used.insert(get<2>(v));
        }
        return h_value;
    }
}

void CBS::get_conflicts(Move const& move1, Move const& move2, std::vector<IntervalInfo>& conflict_times) const{
    auto moves(map->get_valid_moves_copy(move1.id1));
    auto i(map->get_i(move1.id1));
    auto j(map->get_i(move1.id1));
    moves.emplace_back(move1.id1, 0, 0, i, j);
    std::cout << "get_conflicts " << move2 << " vs " << move1.id1 << "-->" << moves << "\n";
    // conflict_times.reserve(moves.size()); // Really only needs to be called once in the life of the program.
    for (auto const &move : moves)
    {
        auto d(Util::distance(i, j, move.i, move.j));
        d = d ? d : 1.0;  // Set wait action to be large
        auto t2(move1.t1+d);
        if(fgreater(t2, move2.t1) && check_conflict({move1.t1,t2,move1.id1,move.id}, move2))
        {
            auto forward(conflict_time({move1.t1,t2,move1.id1,move.id},move2));
            auto backward(conflict_time(move2,{move1.t1,t2,move1.id1,move.id}));
            conflict_times.emplace_back(move.id,forward.first,forward.second,backward.first,backward.second); // Updates the start/end of the conflict times
            // Make sure the 0th conflict is the "core" conflict
            if(conflict_times.size()>1 && move.id == move1.id2){
                // swap
                std::swap(conflict_times.front(),conflict_times.back());
            }
        }
    }
}

std::array<double,3> CBS::maximal_overlapping_time(std::vector<IntervalInfo>& conflict_times) const {
    std::array<double,3> result = {conflict_times[0].back_t1,conflict_times[0].back_t2,0.0};  // Start,stop,score
    for(auto m(conflict_times.begin()+1); m<conflict_times.end(); ++m){
        if(fless(m->back_t2, result[1]) || fgreater(m->back_t1, result[0])){ // Make sure it is a superset of main action
            std::cout << "ERASE " << m->back_t1 << "--" << m->back_t2 << '\n';
            conflict_times.erase(m--);
        }
    }
    result[2] = (result[1] - result[0]) * conflict_times.size();
    return result;
}

std::array<double,3> CBS::best_overlapping_time(std::vector<IntervalInfo>& conflict_times) const {
    std::cout << "BEST overlap on: " << conflict_times[0].back_t1 << "--" << conflict_times[0].back_t2 << "\n";
    std::array<double,3> result = {conflict_times[0].back_t1,conflict_times[0].back_t2,0.0};  // Start,stop,score
    // Compute the intersection
    std::cout << "    " << conflict_times[0].back_t2 << '\n';
    for(auto m(conflict_times.begin()+1); m<conflict_times.end(); ++m){
        if(fless(m->back_t1, result[1]) && fgreater(m->back_t2, result[0])){ // Make sure it is not disjoint
            result[0] = std::max(m->back_t1, result[0]);
            result[1] = std::min(m->back_t2, result[1]);
            m->back_t1 = m->back_t1 > conflict_times[0].back_t1 ? m->back_t1 : conflict_times[0].back_t1;
            m->back_t2 = m->back_t2 < conflict_times[0].back_t2 ? m->back_t2 : conflict_times[0].back_t2;
    std::cout << "    " << m->back_t2 << '\n';
        }else{
            std::cout << "ERASE " << m->back_t1 << "--" << m->back_t2 << '\n';
            conflict_times.erase(m--);
        }
    }
    
    result[2] = result[1] - result[0];
    if (/*config.max_biclique_overlap &&*/ conflict_times.size() > 1)
    {
        // Determine which set gives the max intersection * conflict_times.size()
        // There will always be (at least) one interval that matches that start time of intersection
        // There will always be (at least) one interval that matches that stop time of intersection
        // Try systematically removing these as long as the score increases
        static std::vector<int> t1;
        t1.resize(conflict_times.size()); // Represents indices into conflict_times sorted by start time
        static std::vector<int> t2;
        t2.resize(conflict_times.size());           // Represents indices into conflict_times sorted by stop time
        std::iota(std::begin(t1), std::end(t1), 0); // Fill in with counting numbers...
        std::iota(std::begin(t2), std::end(t2), 0);
        std::sort(t1.begin(), t1.end(), [&](int a, int b) -> bool {
            return fequal(conflict_times[a].back_t1, conflict_times[b].back_t1) ? fless(conflict_times[a].back_t2, conflict_times[b].back_t2) : fless(conflict_times[a].back_t1, conflict_times[b].back_t1); });
        std::sort(t2.begin(), t2.end(), [&](int a, int b) -> bool
                  {
            return fequal(conflict_times[a].back_t2, conflict_times[b].back_t2) ? fless(conflict_times[a].back_t1, conflict_times[b].back_t1) : fless(conflict_times[a].back_t2, conflict_times[b].back_t2); });
        size_t is(0); // Index of start
        size_t ie(0); // Index of end
        static std::deque<int> active; active.resize(0);
        static std::deque<int> ac;
        static std::vector<std::tuple<double,double,std::deque<int>>> ivls; ivls.resize(0);
        while(is<conflict_times.size() || ie<conflict_times.size()){
            if(is<conflict_times.size() && fless(conflict_times[t1[is]].back_t1, conflict_times[t2[ie]].back_t2)){
                active.push_back(t1[is++]);
            }else{
                ac = active; // Copy contents
                for (auto v(ac.rbegin()); v != ac.rend(); ++v)
                {
                    ivls.emplace_back(conflict_times[t1[*v]].back_t1, conflict_times[t2[ie]].back_t2, active);
                    ac.erase(std::next(v).base());
                }
                active.erase(std::remove(active.begin(), active.end(), t1[ie++]), active.end());
            }
        }

    double best(0.0);
    auto const* best_ivl(&ivls[0]);
    for(auto const& ivl:ivls){
        auto score((std::get<1>(ivl) - std::get<0>(ivl)) * std::get<2>(ivl).size()*std::get<2>(ivl).size());
        if (fgreater(score, best))
        {
            best_ivl = &ivl;
            best = score;
        }
    }
    result[0] = std::get<0>(*best_ivl);
    result[1] = std::get<1>(*best_ivl);
    result[2] = best;
    // Keep only wanted stuff... (modify in place)
    if(std::get<2>(*best_ivl).size() < conflict_times.size()){
            int i(0);
            for (auto const &b : std::get<2>(*best_ivl))
            {
                std::swap(conflict_times[i++], conflict_times[b]);
            }
            conflict_times.resize(std::get<2>(*best_ivl).size());
    }
    }
    std::cout << "----" << '\n';
    for(auto m(conflict_times.begin()); m<conflict_times.end(); ++m){
        std::cout << "    " << m->back_t2 << '\n';
    }
    std::cout << "====" << result << '\n';
    return result;
}

void CBS::find_third_party_conflicts(int agent1, Move const &move1,
                                int agent2, Move const &move2,
                                std::vector<std::pair<unsigned,Move>> &cc1,
                                std::vector<std::pair<unsigned,Move>> &cc2,
                                std::list<Conflict> const& conflicts) const
{
    for (auto const &con : conflicts)
    {
    // Third-party conflict with agent 1's action
    if (con.agent1 == agent1 && con.move1.id1 == move1.id1 && con.move1.id2 == move1.id2)
    {
            cc1.emplace_back(con.agent2, con.move2);
            bc_third_party_used++;
    }
    else if (con.agent2 == agent1 && con.move2.id1 == move1.id1 && con.move2.id2 == move1.id2)
    {
            cc1.emplace_back(con.agent1, con.move1);
            bc_third_party_used++;
    }
    // Third-party conflict with agent 2's action
    else if (con.agent1 == agent2 && con.move1.id1 == move2.id1 && con.move1.id2 == move2.id2)
    {
            cc2.emplace_back(con.agent2, con.move2);
            bc_third_party_used++;
    }
    else if (con.agent2 == agent2 && con.move2.id1 == move2.id1 && con.move2.id2 == move2.id2)
    {
            cc2.emplace_back(con.agent1, con.move1);
            bc_third_party_used++;
    }
    }
}

void CBS::get_biclique(int agent1,
                       Move const &move1,
                       int agent2,
                       Move const &move2,
                       std::array<std::list<Constraint>,2> &result,
                       CBS_Node const *const node) const
{
    static std::vector<IntervalInfo> conflicts1; conflicts1.clear();
    static std::vector<IntervalInfo> conflicts2; conflicts2.clear();
    bool a2_wait(move2.id1 == move2.id2);
    bool a1_goal(move2.t2 == CN_INFINITY);
    bool a2_goal(move1.t2 == CN_INFINITY);
    if (move1.id1 == move1.id2) // Agent 1 is waiting.
    {
        if (a2_wait) // both agents are waiting...
        {
            if (a2_goal)
            {
                auto times(conflict_time(move1, move2)); // Updates the start/end of the conflict times
                result[0].emplace_back(agent1, times.first, times.second, move1.id1, move1.id2);
            }
            else
            {
                result[0].push_back(get_wait_constraint(agent1, move1, move2));
            }
            if (a1_goal)
            {
                auto times(conflict_time(move2, move1)); // Updates the start/end of the conflict times
                result[1].emplace_back(agent2, times.first, times.second, move2.id1, move2.id2);
            }
            else
            {
                result[1].push_back(get_wait_constraint(agent2, move2, move1));
            }
            return;
        }
        // Agent1 is waiting and Agent 2 is not waiting.
        // Constrain Agent 1 not to wait
        get_conflicts(move2, move1, conflicts2);  // Which actions for A2 conflict with A1's wait action?
        if (a2_goal) // A1 is at its goal. Avoid it forever.
        {
            auto times(conflict_time(move1, move2)); // Updates the start/end of the conflict times
            result[0].emplace_back(agent1, times.first, times.second, move1.id1, move1.id2);
            // Constrain not to conflict with goal waiting action... forever.
            for (auto const &c : conflicts2)
            {
                result[1].emplace_back(agent2, move2.t1, CN_INFINITY, move2.id1, c.move_id);
            }
        }
        else
        {
            result[0].push_back(get_wait_constraint(agent1, move1, move2));
            // A1 is not at its goal, avoid it at this time.
            for (auto const &c : conflicts2)
            {
                result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
            }
        }
        return;
    }
    else if (a2_wait)
    {
        get_conflicts(move1, move2, conflicts1);
        if (a1_goal) // A2 is at its goal, avoid it forever
        {
            auto times(conflict_time(move2, move1)); // Updates the start/end of the conflict times
            result[1].emplace_back(agent2, times.first, times.second, move2.id1, move2.id2);
            // Constrain not to conflict with goal waiting action... forever.
            for (auto const &c : conflicts1)
            {
                result[0].emplace_back(agent1, move1.t1, CN_INFINITY, move1.id1, c.move_id);
            }
        }
        else
        {
            // Constrain not to wait
            result[1].push_back(get_wait_constraint(agent2, move2, move1));
            // Constrain not to conflict with waiting action
            for (auto const &c : conflicts1)
            {
                result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
                std::cout << ' ' << result[1].back() << '\n';
            }
        }
        return;
    }
    get_conflicts(move1, move2, conflicts1);
    get_conflicts(move2, move1, conflicts2);
    if(node) // Nonzero ptr being passed in means disjoint splitting should be performed.
    {
        static std::vector<std::pair<unsigned, Move>> cc1;
        cc1.clear();
        static std::vector<std::pair<unsigned, Move>> cc2;
        cc2.clear();
        // Find all conflicts with agent1 or agent2, save in cc1, cc2 respectively.
        find_third_party_conflicts(agent1, move1, agent2, move2, cc1, cc2, node->cardinal_conflicts);
        find_third_party_conflicts(agent1, move1, agent2, move2, cc1, cc2, node->semicard_conflicts);
        find_third_party_conflicts(agent1, move1, agent2, move2, cc1, cc2, node->conflicts);
        // There are more conflicts with agent 1's move, collect them into the result.
        if (cc1.size() > cc2.size())
        {
            result[1].emplace_back(agent2, conflicts2[0].fore_t1, conflicts2[0].fore_t2, move2.id1, move2.id2);
            for (auto const &c : conflicts1)
            {
                result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
            }
            for( auto const& p: cc1){
                conflicts1.clear();
                get_conflicts(p.second, move1, conflicts1);
                for (auto const &c : conflicts1)
                {
                    result[0].emplace_back(p.first, c.fore_t1, c.fore_t2, p.second.id1, c.move_id);
                }
            }
        }
        else if (cc2.size() > cc1.size())
        {
            // There are more conflicts of a third-party agent with with agent 2... add them.
            result[0].emplace_back(agent1, conflicts1[0].fore_t1, conflicts1[0].fore_t2, move1.id1, move1.id2);
            for (auto const &c : conflicts2)
            {
                result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
                // std::cout << ' ' << result[1].back() << '\n';
            }
            for( auto const& p: cc2){
                conflicts1.clear();
                get_conflicts(p.second, move2, conflicts1);
                for (auto const &c : conflicts1)
                {
                    result[1].emplace_back(p.first, c.fore_t1, c.fore_t2, p.second.id1, c.move_id);
                }
            }
        }
        else if (cc1.size() && cc1.size() == cc2.size())
        {
            if (conflicts1.size() > conflicts2.size())
            {
                result[1].emplace_back(agent2, conflicts2[0].fore_t1, conflicts2[0].fore_t2, move2.id1, move2.id2);
                for (auto const &c : conflicts1)
                {
                    result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
                }
                for (auto const &p : cc1)
                {
                    conflicts1.clear();
                    get_conflicts(p.second, move1, conflicts1);
                    for (auto const &c : conflicts1)
                    {
                        result[0].emplace_back(p.first, c.fore_t1, c.fore_t2, p.second.id1, c.move_id);
                    }
                }
            }
            else
            {
                // There are more conflicts of a third-party agent with with agent 2... add them.
                result[0].emplace_back(agent1, conflicts1[0].fore_t1, conflicts1[0].fore_t2, move1.id1, move1.id2);
                for (auto const &c : conflicts2)
                {
                    result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
                    // std::cout << ' ' << result[1].back() << '\n';
                }
                for (auto const &p : cc2)
                {
                    conflicts1.clear();
                    get_conflicts(p.second, move2, conflicts1);
                    for (auto const &c : conflicts1)
                    {
                        result[1].emplace_back(p.first, c.fore_t1, c.fore_t2, p.second.id1, c.move_id);
                    }
                }
            }
        }
        else
        {
            if (conflicts1.size() > conflicts2.size())
            {
                for (auto const &c : conflicts1)
                {
                    result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
                    // std::cout << ' ' << result[0].back() << '\n';
                }
                result[1].emplace_back(agent2, conflicts2[0].fore_t1, conflicts2[0].fore_t2, move2.id1, move2.id2);
            }
            else
            {
                for (auto const &c : conflicts2)
                {
                    result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
                    // std::cout << ' ' << result[1].back() << '\n';
                }
                result[0].emplace_back(agent1, conflicts1[0].fore_t1, conflicts1[0].fore_t2, move1.id1, move1.id2);
            }
        }
    }
    else
    {
        // Get overlap intervals for the single move in the 1xN biclique.
        auto c1(maximal_overlapping_time(conflicts2));
        auto c2(maximal_overlapping_time(conflicts1));
        // auto c1(best_overlapping_time(conflicts2));
        // auto c2(best_overlapping_time(conflicts1));
        // std::cout << "c1 vs c2 " << conflicts1.size() << ">?<" << conflicts2.size() << "\n";
        if (conflicts1.size() == conflicts2.size()) // || config.max_biclique_overlap)
        {
            if (c1[2] < c2[2])
            {
                for (auto const &c : conflicts1)
                {
                    result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
                }
                result[1].emplace_back(agent2, c2[0], c2[1], move2.id1, move2.id2);
            }
            else
            {
                for (auto const &c : conflicts2)
                {
                    result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
                }
                result[0].emplace_back(agent1, c1[0], c1[1], move1.id1, move1.id2);
            }
        }
        else if (conflicts1.size() > conflicts2.size())
        {
            // std::cout << "new \n";
            for (auto const &c : conflicts1)
            {
                result[0].emplace_back(agent1, c.fore_t1, c.fore_t2, move1.id1, c.move_id);
                // std::cout << ' ' << result[0].back() << '\n';
            }
            result[1].emplace_back(agent2, c2[0], c2[1], move2.id1, move2.id2);
            // std::cout << "new " << result[1].back() << '\n';
        }
        else
        {
            // std::cout << "new \n";
            for (auto const &c : conflicts2)
            {
                result[1].emplace_back(agent2, c.fore_t1, c.fore_t2, move2.id1, c.move_id);
                // std::cout << ' ' << result[1].back() << '\n';
            }
            result[0].emplace_back(agent1, c1[0], c1[1], move1.id1, move1.id2);
            // std::cout << "new " << result[0].back() << '\n';
        }
    }
}

void CBS::get_split_constraints(int agent1,
                                Move const &move1,
                                int agent2,
                                Move const &move2,
                                std::array<std::list<Constraint>, 2> &result,
                                CBS_Node const *const node) const
{
    bool a1_wait(move1.id1 == move1.id2);
    bool a1_goal(move2.t2 == CN_INFINITY);
    bool a2_wait(move2.id1 == move2.id2);
    bool a2_goal(move1.t2 == CN_INFINITY);
    if(config.use_bicliques)
    {
        get_biclique(agent1, move1, agent2, move2, result, node);
        std::cout << "BICLIQUE " << result << "\n";
    }
    else if (a1_wait || a1_goal || a2_wait || a2_goal)
    {
        if (a1_wait)
        {
            result[0].push_back(get_wait_constraint(agent1, move1, move2));
        }
        else if (a1_goal)
        {
            result[0].emplace_back(agent1, move1.t1, CN_INFINITY, move1.id1, move1.id2);
        }
        else
        {
            auto times(conflict_time(move1, move2)); // Updates the start/end of the conflict times
            result[0].emplace_back(agent1, times.first, times.second, move1.id1, move1.id2);
        }
        // Second agent's constraint...
        if (a2_wait)
        {
            // ... is a wait action.
            result[1].push_back(get_wait_constraint(agent2, move2, move1));
        }
        else if (a2_goal)
        {
            // ... conflicts at agent 1's goal.
            result[1].emplace_back(agent2, move2.t1, CN_INFINITY, move2.id1, move2.id2);
        }
        else
        {
            // ... conflicts at some other point.
            auto times(conflict_time(move2, move1)); // Updates the start/end of the conflict times
            result[1].emplace_back(agent2, times.first, times.second, move2.id1, move2.id2);
        }
        std::cout << "new " << result[0].back() << '\n'
        << "new " << result[1].back() << '\n';
    }
    else
    {
        {
            auto times(conflict_time(move1, move2)); // Updates the start/end of the conflict times
            result[0].emplace_back(agent1, times.first, times.second, move1.id1, move1.id2);
        }
        {
            auto times(conflict_time(move2, move1)); // Updates the start/end of the conflict times
            result[1].emplace_back(agent2, times.first, times.second, move2.id1, move2.id2);
        }
    }
}

Conflict CBS::get_conflict(std::list<Conflict> &conflicts) const
{
    auto best_it = conflicts.cbegin();
    for(auto it = conflicts.cbegin(); it != conflicts.cend(); it++)
    {
        if(it->overcost > 0)
        {
            if(best_it->overcost < it->overcost || (fabs(best_it->overcost - it->overcost) < CN_EPSILON && best_it->t < it->t))
                best_it = it;
        }
        else if(best_it->t < it->t)
            best_it = it;
    }

    Conflict conflict = *best_it;
    conflicts.erase(best_it);
    return conflict;
}

Solution CBS::find_solution(const Map &map, const Task &task, const Config &cfg)
{
    config = cfg;
    this->map = &map;
    h_values.init(map.get_size(), task.get_agents_size());
    for(int i = 0; i < int(task.get_agents_size()); i++)
    {
        Agent agent = task.get_agent(i);
        h_values.count(map, agent);
    }
    auto t = std::chrono::high_resolution_clock::now();
    int cardinal_solved = 0, semicardinal_solved = 0;
    int dj_used = 0;
    int bp_used = 0;
    if(!this->init_root(map, task))
        return solution;
    solution.init_time = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - t);
    solution.found = true;
    CBS_Node node;
    std::chrono::duration<double> time_spent;
    int expanded(1);
    double time(0);
    //std::list<Conflict> conflicts;
    Conflict conflict;
    std::vector<int> conflicting_agents;
    std::vector<std::pair<int, int>> conflicting_pairs;
    int low_level_searches(0);
    int low_level_expanded(0);
    int id = 2;
    do
    {
        auto parent = tree.get_front();
        node = *parent;
        std::cout << "\nExpand " << node << "\n";

        auto time_now = std::chrono::high_resolution_clock::now();
        bool cardinal(false);
        //bool semi_cardinal(false);
        if(parent->conflicts.empty() && parent->semicard_conflicts.empty() && parent->cardinal_conflicts.empty())
        {
            break; //i.e. no conflicts => solution found
        }

        auto paths = get_paths(&node, task.get_agents_size());
        TRDConflictSet trdConflicts;
        std::list<Interval> trdIntervals;
        std::cout << "PATHS " << paths << '\n';
        if (config.use_trdp && (find_multi_agent_wait(trdIntervals, paths) /* || find_multi_agent_loops(trdConflicts, paths)*/)) {
            ++solution.loops_found;
            std::cout << "TRD conflict \n";
            std::list<CBS_Node> new_nodes;
            for (unsigned agent(0); agent < paths.size(); ++agent) {
              std::list<Constraint> constraints;
              Constraint new_constraint;
              double ub(CN_INFINITY);
              get_constraints(&node, agent, constraints, ub);
              bool found(false);
              for (auto const &interval : trdIntervals) {
                for (unsigned ix(0); ix < paths[agent].nodes.size() - 1; ++ix) {
                  if (fleq(paths[agent].nodes[ix].g, interval.first) &&
                      fgeq(paths[agent].nodes[ix + 1].g, interval.second)) {
                        assert(paths[agent].nodes[ix].id == paths[agent].nodes[ix+1].id); 
                    new_constraint = Constraint(agent, interval.first,
                                             interval.second,
                                             paths[agent].nodes[ix].id,
                                             paths[agent].nodes[ix].id);
                    constraints.push_back(new_constraint);
                    found = true;
                    break;
                  }
                }
                if (found) {
                  break;
                }
              }
              TRDConstraintSet trd_constraints;
              found = false;
              for(auto const& c: trdConflicts){
                // Make an explicit constraint
                sNode *start = nullptr;
                for (unsigned ix(0); ix < paths[agent].nodes.size() - 1; ++ix) {
                  if (!start) {
                    if (fgeq(paths[agent].nodes[ix].g, c.interval.first) &&
                        fleq(paths[agent].nodes[ix].g, c.interval.second)) {
                      start = &paths[agent].nodes[ix];
                    }
                  } else if (fequal(start->g + c.offset,
                                    paths[agent].nodes[ix].g)) {
                    found = true;
                    new_constraint = Constraint(
                        agent, paths[agent].nodes[ix].g - CN_EPSILON,
                        paths[agent].nodes[ix].g + CN_EPSILON,
                        paths[agent].nodes[ix - 1].id,
                        paths[agent].nodes[ix].id);
                    constraints.push_back(new_constraint);
                    break;
                  }
                }
                if (found) {
                  break;
                }

                //trd_constraints.emplace(c, agent);
              }
              get_trd_constraints(
                  &node, agent,
                  trd_constraints); // Get rest of constraints for agent
              sPath pathA;
              pathA = planner.find_path(task.get_agent(agent), map,
                                    constraints, trd_constraints, h_values, ub);
              low_level_searches++;
              low_level_expanded += pathA.expanded;
              if (pathA.cost > 0) {
                auto newNode(*parent);
                newNode.parent = parent;
                newNode.paths = {pathA};
                newNode.id = id++;
                newNode.trd_constraints = trd_constraints;
                newNode.constraints.push_back(new_constraint);
                find_new_conflicts(
                    map, task, newNode, paths, pathA, newNode.conflicts,
                    newNode.semicard_conflicts, newNode.cardinal_conflicts,
                    low_level_searches, low_level_expanded);
                time_spent =
                    std::chrono::duration_cast<std::chrono::duration<double>>(
                        std::chrono::high_resolution_clock::now() - time_now);
                time += time_spent.count();
                newNode.h = get_hl_heuristic(newNode.cardinal_conflicts);
                newNode.cost += newNode.h;
                std::cout << "NODE" << newNode << '\n';
                if (config.use_bypass && fgeq(paths[agent].cost, pathA.cost) &&
                    newNode.conflicts_num <= parent->conflicts_num) {
                  ++solution.loop_bypasses;
                  ++bp_used;
                  tree.add_node(newNode);
                  newNode.id_str += ".";
                  parent->conflicts.clear();
                  parent->cardinal_conflicts.clear();
                  parent->semicard_conflicts.clear();
                  break;
                } else {
                  newNode.id_str += char(agent+65);
                  new_nodes.push_back(newNode);
                }
              }
            }
            for(auto const& newNode: new_nodes){
                tree.add_node(newNode);
            }
            continue;
        }
        else if(!parent->cardinal_conflicts.empty())
        {
            conflict = get_conflict(parent->cardinal_conflicts);
            cardinal_solved++;
            cardinal = true;
        }
        else if(!parent->semicard_conflicts.empty())
        {
            conflict = get_conflict(parent->semicard_conflicts);
            semicardinal_solved++;
            //semi_cardinal = true;
        }
        else
        {
            conflict = get_conflict(parent->conflicts);
        }
		// split_edge(conflict); // TODO why is this here
        time_spent = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - time_now);
        time += time_spent.count();
        expanded++;

        auto & conflicts = parent->conflicts;
        auto & cardinal_conflicts = parent->cardinal_conflicts;
        auto & semicard_conflicts = parent->semicard_conflicts;
        //auto conflicts2 = parent->conflicts;
        //auto cardinal_conflicts2 = parent->cardinal_conflicts;
        //auto semicard_conflicts2 = parent->semicard_conflicts;
        //sparse
        //std::cout << "Conflict " << conflict << '\n';
        //std::cout << "Conflicts " << conflicts << '\n';
        //std::cout << "Cardinal conflicts " << cardinal_conflicts << '\n';
        //std::cout << "Semi-cardinal conflicts " << cardinal_conflicts << '\n';
        node.cost -= node.h;

        std::array<std::list<Constraint>,2> constraints;
        std::array<TRDConstraintSet,2> trd_constraints;
        double ub1(CN_INFINITY);
        double ub2(CN_INFINITY);
        get_constraints(&node, conflict.agent1, constraints[0], ub1);
        get_trd_constraints(&node, conflict.agent1, trd_constraints[0]);
        get_constraints(&node, conflict.agent2, constraints[1], ub2);
        get_trd_constraints(&node, conflict.agent2, trd_constraints[1]);
        /*std::vector<Constraint> cached;
        cached.insert(cached.end(), constraints[0].begin(), constraints[0].end());
        cached.insert(cached.end(), constraints[1].begin(), constraints[1].end());
        std::sort(cached.begin(), cached.end());
        std::cout << cached << '\n';*/
        
        static std::array<std::list<Constraint>,2> new_constraints;
        /*std::cout << "EXPAND " << node.id_str << '\n';
        std::cout << "SPLIT ON " << conflict << '\n';
        if (cardinal)
        {
            MProp mp;
            mp.pairwise_constraint_search(task.get_agent(conflict.agent1),
                                          task.get_agent(conflict.agent2),
                                          map, constraints[0], constraints[1],
                                          paths[conflict.agent1],
                                          paths[conflict.agent2],
                                          ub1, ub2,
                                          h_values, config.precision,
                                          new_constraints);
        }
        
        if(new_constraints[0].empty() || new_constraints[1].empty())
        {*/
            new_constraints[0].clear();
            new_constraints[1].clear();
            get_split_constraints(conflict.agent1,
                                  conflict.move1,
                                  conflict.agent2,
                                  conflict.move2,
                                  new_constraints,
                                  config.use_disjoint_splitting ? parent : nullptr);
            bc_used += (new_constraints[0].size() > 1 || new_constraints[1].size() > 1);
        //}
        constraints[0].insert(constraints[0].begin(),new_constraints[0].begin(),new_constraints[0].end());
        constraints[1].insert(constraints[1].begin(),new_constraints[1].begin(),new_constraints[1].end());
        std::cout << "ALL " << constraints << '\n';
        std::cout << "NEW SPLIT on " << new_constraints << '\n';
        sPath pathA;
        //if(!config.use_cardinal || !config.cache_paths)
        {
            pathA = planner.find_path(task.get_agent(conflict.agent1), map, constraints[0], trd_constraints[0], h_values, ub1);
            low_level_searches++;
            low_level_expanded += pathA.expanded;
        }
        if(config.use_bypass && pathA.cost > 0 && fgeq(paths[conflict.agent1].cost, pathA.cost)){
            // Bypass!
            auto newNode(*parent);
            newNode.parent = parent;
            newNode.paths = {pathA};
            newNode.id = id++;
            find_new_conflicts(map, task, newNode, paths, pathA, conflicts, semicard_conflicts, cardinal_conflicts, low_level_searches, low_level_expanded);
            //find_new_conflicts(map, task, newNode, paths, pathA, conflicts2, semicard_conflicts2, cardinal_conflicts2, low_level_searches, low_level_expanded);
            if(newNode.conflicts_num < parent->conflicts_num)
            {
                ++bp_used;
                tree.add_node(newNode);
                parent->conflicts.clear();
                parent->cardinal_conflicts.clear();
                parent->semicard_conflicts.clear();
                continue;
            }
        }
        //else
        //    pathA = conflict.path1;

        sPath pathB;
        //if(!config.use_cardinal || !config.cache_paths)
        {
            pathB = planner.find_path(task.get_agent(conflict.agent2), map, constraints[1], trd_constraints[1], h_values, ub2);
            low_level_searches++;
            low_level_expanded += pathB.expanded;
        }
        if(config.use_bypass && pathB.cost > 0 && fgeq(paths[conflict.agent2].cost, pathB.cost)){
            // Bypass!
            auto newNode(*parent);
            newNode.parent = parent;
            newNode.paths = {pathB};
            newNode.id = id++;
            find_new_conflicts(map, task, newNode, paths, pathB, conflicts, semicard_conflicts, cardinal_conflicts, low_level_searches, low_level_expanded);
            //find_new_conflicts(map, task, newNode, paths, pathB, conflicts2, semicard_conflicts2, cardinal_conflicts2, low_level_searches, low_level_expanded);
            if(newNode.conflicts_num < parent->conflicts_num)
            {
                ++bp_used;
                tree.add_node(newNode);
                parent->conflicts.clear();
                parent->cardinal_conflicts.clear();
                parent->semicard_conflicts.clear();
                continue;
            }
        }
        //parent->conflicts.clear();
        //parent->cardinal_conflicts.clear();
        //parent->semicard_conflicts.clear();
        //else
        //    pathB = conflict.path2;

        CBS_Node right({pathA}, parent, new_constraints[0], node.cost + pathA.cost - get_cost(node, conflict.agent1), 0, node.total_cons + 1);
        CBS_Node left({pathB}, parent, new_constraints[1], node.cost + pathB.cost - get_cost(node, conflict.agent2), 0, node.total_cons + 1);
        bool inserted = false;
        if(config.use_disjoint_splitting)
        {
            ++dj_used;
            Constraint positive;
            int agent1positives(0), agent2positives(0);
            if (new_constraints[0].size() == 1 && new_constraints[1].size() > 1)
            {
                agent2positives = 1; // Choose agent 2 for positive
            }
            else if (new_constraints[1].size() == 1 && new_constraints[0].size() > 1)
            {
                agent1positives = 1; // Choose agent 1 for positive
            }
            else
            {
                for (auto c : constraints[0])
                    if (c.positive)
                        agent1positives++;
                for (auto c : constraints[1])
                    if (c.positive)
                        agent2positives++;
            }
            if (conflict.move1.id1 != conflict.move1.id2 &&
                agent2positives > agent1positives &&
                pathA.cost > 0)
            {
                positive = Constraint(conflict.agent1, new_constraints[0].begin()->t1, new_constraints[0].begin()->t2, conflict.move1.id1, conflict.move1.id2, true);
                if(check_positive_constraints(constraints[0], positive))
                {
                    left.positive_constraint = positive;
                    left.total_cons++;
                    constraints[1].push_back(left.positive_constraint);
                    inserted = true;
                    std::cout<<"added positive to "<<positive.agent<<"\n\n";
                }
            }
            if (!inserted &&
                conflict.move2.id1 != conflict.move2.id2 &&
                pathB.cost > 0)
            {
                positive = Constraint(conflict.agent2, new_constraints[1].begin()->t1, new_constraints[1].begin()->t2, conflict.move2.id1, conflict.move2.id2, true);
                if(check_positive_constraints(constraints[1], positive))
                {
                    right.positive_constraint = positive;
                    right.total_cons++;
                    constraints[0].push_back(right.positive_constraint);
                    inserted = true;
                }
            }
            if (!inserted &&
                conflict.move1.id1 != conflict.move1.id2 &&
                pathA.cost > 0)
            {
                positive = Constraint(conflict.agent1, new_constraints[0].begin()->t1, new_constraints[0].begin()->t2, conflict.move1.id1, conflict.move1.id2, true);
                if(check_positive_constraints(constraints[0], positive))
                {
                    inserted = true;
                    left.positive_constraint = positive;
                    left.total_cons++;
                    constraints[1].push_back(left.positive_constraint);
                }
            }
        }
        std::cout << "Constraints\n";
        for(auto const& c:constraints){
        for(auto const& y:c){
            std::cout << y << '\n';
        }
        std::cout << "---------\n";
        }
        // TODO: comment this out for runtime
        right.id_str = node.id_str + "0";
        left.id_str = node.id_str + "1";
        right.id = id++;
        left.id = id++;
        if(pathA.cost > 0 && validate_constraints(constraints[0], pathA.agentID))
        {
            time_now = std::chrono::high_resolution_clock::now();
            find_new_conflicts(map, task, right, paths, pathA, conflicts, semicard_conflicts, cardinal_conflicts, low_level_searches, low_level_expanded);
            //find_new_conflicts(map, task, right, paths, pathA, conflicts2, semicard_conflicts2, cardinal_conflicts2, low_level_searches, low_level_expanded);
            time_spent = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - time_now);
            time += time_spent.count();
            if(right.cost > 0)
            {
                right.h = get_hl_heuristic(right.cardinal_conflicts);
                right.cost += right.h;
                tree.add_node(right);
                std::cout << "NODE<a=" << pathA.agentID << ",path=" << pathA << ",cons=" << constraints[0] << "> " << right.id_str << '\n';
            }
        }
        if(pathB.cost > 0 && validate_constraints(constraints[1], pathB.agentID))
        {
            time_now = std::chrono::high_resolution_clock::now();
            find_new_conflicts(map, task, left, paths, pathB, conflicts, semicard_conflicts, cardinal_conflicts, low_level_searches, low_level_expanded);
            //find_new_conflicts(map, task, left, paths, pathB, conflicts2, semicard_conflicts2, cardinal_conflicts2, low_level_searches, low_level_expanded);
            time_spent = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - time_now);
            time += time_spent.count();           
            if(left.cost > 0)
            {
                left.h = get_hl_heuristic(left.cardinal_conflicts);
                left.cost += left.h;
                tree.add_node(left);
                std::cout << "NODE<a=" << pathB.agentID << ",path=" << pathB << ",cons=" << constraints[1] << "> " << left.id_str << '\n';
            }
        }
        time_spent = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - t);
        if(time_spent.count() > config.timelimit)
        {
            solution.found = false;
            break;
        }
        parent->conflicts.clear();
        parent->cardinal_conflicts.clear();
        parent->semicard_conflicts.clear();
        std::cout << "RIGHT " << right << "\n";
        std::cout << "LEFT " << left << "\n";
    }
    while(tree.get_open_size() > 0);
    if(node.conflicts_num != 0){
        solution.found = false;
    }
    solution.paths = get_paths(&node, task.get_agents_size());
    solution.flowtime = node.cost;
    solution.low_level_expansions = low_level_searches;
    solution.low_level_expanded = double(low_level_expanded)/std::max(low_level_searches, 1);
    solution.high_level_expanded = expanded;
    solution.high_level_generated = int(tree.get_size());
    for(auto path:solution.paths)
        solution.makespan = (solution.makespan > path.cost) ? solution.makespan : path.cost;
    solution.time = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - t);
    solution.check_time = time;
    solution.cardinal_solved = cardinal_solved;
    solution.semicardinal_solved = semicardinal_solved;
    solution.dj_used = dj_used;
    solution.bc_used = bc_used;
    solution.bp_used = bp_used;
    solution.bc_third_party_used = bc_third_party_used;

    return solution;
}

bool CBS::check_positive_constraints(std::list<Constraint> constraints, Constraint constraint)
{
    std::list<Constraint> positives;
    for(auto c: constraints)
        if(c.positive && c.agent == constraint.agent)
            positives.push_back(c);

    for(auto p: positives)
    {
        if(p.id1 == constraint.id1 && p.id2 == constraint.id2 && p.t1 - CN_EPSILON < constraint.t1 && p.t2 + CN_EPSILON > constraint.t2) // agent needs to perform two equal actions simultaneously => it's impossible
            return false;
        if(p.id1 == constraint.id1 && p.id2 == constraint.id2 && constraint.t1 - CN_EPSILON < p.t1 && constraint.t2 + CN_EPSILON > p.t2)
            return false;
    }
    return true;
}

bool CBS::validate_constraints(std::list<Constraint> constraints, int agent)
{
    std::list<Constraint> positives;
    for(auto c: constraints)
        if(c.positive && c.agent == agent)
            positives.push_back(c);
    for(auto p: positives)
        for(auto c: constraints)
        {
            if(c.positive)
                continue;
            if(p.agent == c.agent && p.id1 == c.id1 && p.id2 == c.id2) //if the same action
                if(p.t1 > c.t1 - CN_EPSILON && p.t2 < c.t2 + CN_EPSILON) //if the whole positive interval is inside collision interval
                    return false;
        }
    return true;
}

void CBS::find_new_conflicts(const Map &map, const Task &task, CBS_Node &node, std::vector<sPath> &paths, const sPath &path,
                             const std::list<Conflict> &conflicts, const std::list<Conflict> &semicard_conflicts, const std::list<Conflict> &cardinal_conflicts,
                             int &low_level_searches, int &low_level_expanded)
{
    auto oldpath = paths[path.agentID];
    paths[path.agentID] = path;
    auto new_conflicts = get_all_conflicts(paths, path.agentID);
    std::cout << "Check " << path.agentID << ' ' << paths << '\n';
    paths[path.agentID] = oldpath;
    static std::list<Conflict> conflictsA, semicard_conflictsA, cardinal_conflictsA;
    conflictsA.clear();
    semicard_conflictsA.clear();
    cardinal_conflictsA.clear();
    for(auto const& c: conflicts)
        if(c.agent1 != path.agentID && c.agent2 != path.agentID)
            conflictsA.push_back(c);
    for(auto const& c: semicard_conflicts)
        if(c.agent1 != path.agentID && c.agent2 != path.agentID)
            semicard_conflictsA.push_back(c);
    for(auto const& c: cardinal_conflicts)
        if(c.agent1 != path.agentID && c.agent2 != path.agentID)
            cardinal_conflictsA.push_back(c);
    if(!config.use_cardinal)
    {
        node.conflicts = conflictsA;
        for(auto const& n:new_conflicts)
            node.conflicts.push_back(n);
        node.cardinal_conflicts.clear();
        node.semicard_conflicts.clear();
        node.conflicts_num = node.conflicts.size();
        return;
    }
    for(auto c: new_conflicts)
    {
        if(path.agentID == c.agent1)
        {
            std::array<std::list<Constraint>,2> constraints;
            double ub1(CN_INFINITY);
            double ub2(CN_INFINITY);
            std::array<TRDConstraintSet,2> trd_constraints;
            get_trd_constraints(&node, c.agent1, trd_constraints[0]);
            get_trd_constraints(&node, c.agent2, trd_constraints[1]);
            get_constraints(&node, c.agent1, constraints[0], ub1);
            get_constraints(&node, c.agent2, constraints[1], ub2);
            get_split_constraints(c.agent1, c.move1, c.agent2, c.move2, constraints);
            auto new_pathA = planner.find_path(task.get_agent(c.agent1), map, constraints[0], trd_constraints[0], h_values, ub1);
            auto new_pathB = planner.find_path(task.get_agent(c.agent2), map, constraints[1], trd_constraints[1], h_values, ub2);
            double old_cost = get_cost(node, c.agent2);

            if(new_pathA.cost < 0 && new_pathB.cost < 0)
            {
                node.cost = -1;
                return;
            }
            else if (new_pathA.cost < 0)
            {
                c.overcost = new_pathB.cost - old_cost;
                cardinal_conflictsA.push_back(c);
            }
            else if (new_pathB.cost < 0)
            {
                c.overcost = new_pathA.cost - path.cost;
                cardinal_conflictsA.push_back(c);
            }
            else if(new_pathA.cost > path.cost && new_pathB.cost > old_cost)
            {
                c.overcost = std::min(new_pathA.cost - path.cost, new_pathB.cost - old_cost);
                cardinal_conflictsA.push_back(c);
            }
            else if(new_pathA.cost > path.cost || new_pathB.cost > old_cost)
            {
                semicard_conflictsA.push_back(c);
            }
            else
            {
                conflictsA.push_back(c);
            }
            low_level_searches += 2;
            low_level_expanded += (new_pathA.expanded + new_pathB.expanded);
        }
        else
        {
            std::array<std::list<Constraint>,2> constraints;
            double ub1(CN_INFINITY);
            double ub2(CN_INFINITY);
            std::array<TRDConstraintSet,2> trd_constraints;
            get_trd_constraints(&node, c.agent1, trd_constraints[0]);
            get_trd_constraints(&node, c.agent2, trd_constraints[1]);
            get_constraints(&node, c.agent1, constraints[1], ub1);
            get_constraints(&node, c.agent2, constraints[0], ub2);
            get_split_constraints(c.agent2, c.move2, c.agent1, c.move1, constraints);
            auto new_pathA = planner.find_path(task.get_agent(c.agent2), map, constraints[0], trd_constraints[0], h_values, ub1);
            auto new_pathB = planner.find_path(task.get_agent(c.agent1), map, constraints[1], trd_constraints[1], h_values, ub2);
            double old_cost = get_cost(node, c.agent1);

            if(new_pathA.cost < 0 && new_pathB.cost < 0)
            {
                node.cost = -1;
                return;
            }
            else if (new_pathA.cost < 0)
            {
                c.overcost = new_pathB.cost - old_cost;
                cardinal_conflictsA.push_back(c);
            }
            else if (new_pathB.cost < 0)
            {
                c.overcost = new_pathA.cost - path.cost;
                cardinal_conflictsA.push_back(c);
            }
            else if(fgreater(new_pathA.cost, path.cost) && fgreater(new_pathB.cost, old_cost))
            {
                c.overcost = std::min(new_pathA.cost - path.cost, new_pathB.cost - old_cost);
                cardinal_conflictsA.push_back(c);
            }
            else if(fgreater(new_pathA.cost, path.cost) || fgreater(new_pathB.cost, old_cost))
            {
                semicard_conflictsA.push_back(c);
            }
            else
            {
                conflictsA.push_back(c);
            }
            low_level_searches += 2;
            low_level_expanded += (new_pathA.expanded + new_pathB.expanded);
        }
    }

    node.conflicts = conflictsA;
    node.semicard_conflicts = semicard_conflictsA;
    node.cardinal_conflicts = cardinal_conflictsA;
    node.conflicts_num = conflictsA.size() + semicard_conflictsA.size() + cardinal_conflictsA.size();
    return;
}

void CBS::get_trd_constraints(CBS_Node *node, int agent_id,
                              TRDConstraintSet &constraints) const {
  CBS_Node *curNode = node;
  while (curNode->parent != nullptr) {
    for (auto const &c : node->trd_constraints) {
      if (c.agent == agent_id) {
        constraints.insert(c);
      }
    }
    curNode = curNode->parent;
  }
}

void CBS::get_constraints(CBS_Node *node, int agent_id, std::list<Constraint>& constraints, double& ub)
{
    ub = CN_INFINITY;
    CBS_Node *curNode = node;
    while (curNode->parent != nullptr)
    {
        for (auto const &c : curNode->constraints)
        {
            if (agent_id < 0 || c.agent == agent_id)
            {
                constraints.push_back(c);
            }
        }
        if(curNode->cost_constraint.agent == agent_id)
        {
            ub = std::min(ub, curNode->cost_constraint.ub);
        }
        if(curNode->positive_constraint.agent == agent_id)
        {
            constraints.push_back(curNode->positive_constraint);
        }
        curNode = curNode->parent;
    }
}

bool CBS::find_multi_agent_wait(std::list<Interval> &ivls,
                              std::vector<sPath> paths) const {
  static std::vector<std::list<std::pair<double, double>>> loops;
  loops.resize(paths.size());
  for (auto &loop : loops) {
    loop.clear();
  }
  unsigned last_waits(0);
  unsigned num_loops(0);
  unsigned other(0);
  unsigned small_size(9999999);
  for (unsigned a(0); a < paths.size(); ++a) {
    if (paths[a].nodes.empty()) {
      return false;
    }
    for (unsigned i(0); i < paths[a].nodes.size() - 1; ++i) {
      if (paths[a].nodes.at(i).id == paths[a].nodes.at(i + 1).id) {
        if (paths[a].nodes.at(i + 1).g == CN_INFINITY) {
          ++last_waits;
        }
        ++num_loops;
        // std::cout << paths[a]->at(i) << "-->" << paths[a]->at(j) << "\n";
        loops[a].emplace_back(i, i+1);
      }
    }
    if (loops[a].empty()) {
      return false; // All agents must have a loop, otherwise, no multi-agent
                    // loop can occur
    }
    if (loops[a].size() < small_size) {
      other = a;
      small_size = loops[a].size();
    }
  }
  // If not disappearing at goal, ignore if all loops are last waits.
  if (last_waits == num_loops) {
    return false;
  }
  // std::cout << "loops n\n";
  // Check whether for some pair of loops in other, all other agents have a
  // corresponsing pair, such that the offset from other is identical between
  // the first and second element in the pair.
  unsigned num_matches(0);
  //unsigned waits(0);
  for (auto const &i : loops[other]) {
    static std::vector<std::pair<sNode, sNode>> match;
    match.clear();
    auto aBegin1(paths[other].nodes.at(i.first).g);
    auto aEnd1(paths[other].nodes.at(i.first + 1).g);
    auto aBegin2(paths[other].nodes.at(i.second - 1).g);
    auto aEnd2(paths[other].nodes.at(i.second).g);
    bool allmatched(true);

    bool allLast(aEnd2 == CN_INFINITY);
    auto minStartTime(aBegin1);
    auto maxStartTime(aBegin1);
    auto minEndTime(aEnd2);
    for (unsigned b(0); b < paths.size(); ++b) {
      if (b == other) {
        continue;
      }
      bool found(false);

      for (auto const &j : loops[b]) {
        auto bBegin1(paths[b].nodes.at(j.first).g);
        auto bEnd1(paths[b].nodes.at(j.first + 1).g);
        auto bBegin2(paths[b].nodes.at(j.second - 1).g);
        auto bEnd2(paths[b].nodes.at(j.second).g);
        // Check for temporal overlap!
        if ((bEnd1 > aBegin1 && bEnd1 <= aEnd1 && bEnd2 > aBegin2 &&
             bEnd2 <= aEnd2) || // b end is between
            (bBegin1 >= aBegin1 && bBegin1 < aEnd1 && bBegin2 >= aBegin2 &&
             bBegin2 < aEnd2) || // b begin is between
            (aEnd1 > bBegin1 && aEnd1 < bEnd1 && aEnd2 > bBegin2 &&
             aEnd2 <= bEnd2) || // a end is between
            (aBegin1 >= bBegin1 && aBegin1 < bEnd1 && aBegin2 >= bBegin2 &&
             aBegin2 < bEnd2)) // a begin is between
        {
          found = true;
          minStartTime = std::min(minStartTime, bBegin1);
          maxStartTime = std::max(maxStartTime, bBegin1);
          minEndTime = std::min(minEndTime, bEnd2);
          allLast = (allLast && bEnd2 == CN_INFINITY);
          break;
        }
      }
      if (!found) {
        allmatched = false;
        break;
      }
    }
    if (!allLast && allmatched) {
      ++num_matches;
      // we can create the constraints.
      ivls.emplace_back(maxStartTime, minEndTime);
    }
  }
  return num_matches > 0;
}

bool CBS::find_multi_agent_loops(TRDConflictSet &trds,
                              std::vector<sPath> paths) const {
  static std::vector<std::list<std::pair<double, double>>> loops;
  loops.resize(paths.size());
  for (auto &loop : loops) {
    loop.clear();
  }
  unsigned last_waits(0);
  unsigned num_loops(0);
  unsigned other(0);
  unsigned small_size(9999999);
  for (unsigned a(0); a < paths.size(); ++a) {
    if (paths[a].nodes.empty()) {
      return false;
    }
    for (unsigned i(0); i < paths[a].nodes.size() - 1; ++i) {
      for (unsigned j(i + 1); j < paths[a].nodes.size(); ++j) {
        if (paths[a].nodes.at(i).id == paths[a].nodes.at(j).id) {
          if (paths[a].nodes.at(j).g == CN_INFINITY) {
            ++last_waits;
          }
          ++num_loops;
          // std::cout << paths[a]->at(i) << "-->" << paths[a]->at(j) << "\n";
          loops[a].emplace_back(i, j);
        }
      }
    }
    if (loops[a].empty()) {
      return false; // All agents must have a loop, otherwise, no multi-agent
                    // loop can occur
    }
    if (loops[a].size() < small_size) {
      other = a;
      small_size = loops[a].size();
    }
  }
  // If not disappearing at goal, ignore if all loops are last waits.
  if (last_waits == num_loops) {
    return false;
  }
  // std::cout << "loops n\n";
  // Check whether for some pair of loops in other, all other agents have a
  // corresponsing pair, such that the offset from other is identical between
  // The first and second element in the pair.
  unsigned num_matches(0);
  //unsigned waits(0);
  for (auto const &i : loops[other]) {
    static std::vector<std::pair<sNode, sNode>> match;
    match.clear();
    auto aBegin1(paths[other].nodes.at(i.first).g);
    auto aEnd1(paths[other].nodes.at(i.first + 1).g);
    auto aBegin2(paths[other].nodes.at(i.second - 1).g);
    auto aEnd2(paths[other].nodes.at(i.second).g);
    bool allmatched(true);

    bool allLast(aEnd2 == CN_INFINITY);
    auto minStartTime(aBegin1);
    auto maxStartTime(aBegin1);
    auto minEndTime(aEnd2);
    for (unsigned b(0); b < paths.size(); ++b) {
      if (b == other) {
        continue;
      }
      bool found(false);

      for (auto const &j : loops[b]) {
        auto bBegin1(paths[b].nodes.at(j.first).g);
        auto bEnd1(paths[b].nodes.at(j.first + 1).g);
        auto bBegin2(paths[b].nodes.at(j.second - 1).g);
        auto bEnd2(paths[b].nodes.at(j.second).g);
        // Check for temporal overlap!
        if ((bEnd1 > aBegin1 && bEnd1 <= aEnd1 && bEnd2 > aBegin2 &&
             bEnd2 <= aEnd2) || // b end is between
            (bBegin1 >= aBegin1 && bBegin1 < aEnd1 && bBegin2 >= aBegin2 &&
             bBegin2 < aEnd2) || // b begin is between
            (aEnd1 > bBegin1 && aEnd1 < bEnd1 && aEnd2 > bBegin2 &&
             aEnd2 <= bEnd2) || // a end is between
            (aBegin1 >= bBegin1 && aBegin1 < bEnd1 && aBegin2 >= bBegin2 &&
             aBegin2 < bEnd2)) // a begin is between
        {
          // Check whether the temporally-relative time offsets match
          //if (bBegin1 - aBegin1 == bBegin2 - aBegin2) {
          if (bBegin1 - aBegin1 == bEnd2 - aEnd2) {
            // The offsets match.
            found = true;
            minStartTime = std::min(minStartTime, bBegin1);
            maxStartTime = std::max(maxStartTime, bBegin1);
            minEndTime = std::min(minEndTime, bEnd2);
            allLast = (allLast && bEnd2 == CN_INFINITY);
            break;
          }
        }
      }
      if (!found) {
        allmatched = false;
        break;
      }
    }
    if (!allLast && allmatched) {
      ++num_matches;
      // we can create the constraints.
      trds.emplace(minStartTime, maxStartTime, minEndTime - minStartTime);
    }
  }
  return num_matches > 0;
}

Conflict CBS::check_paths(const sPath &pathA, const sPath &pathB)
{
    unsigned int a(0), b(0);
    auto nodesA = pathA.nodes;
    auto nodesB = pathB.nodes;
    while(a < nodesA.size() - 1 || b < nodesB.size() - 1)
    {
        double dist = Util::distance(map->get_i(nodesA[a].id), map->get_j(nodesA[a].id), map->get_i(nodesB[b].id), map->get_j(nodesB[b].id)) - CN_EPSILON;
        if(a < nodesA.size() - 1 && b < nodesB.size() - 1) // if both agents have not reached their goals yet
        {
            if(dist < (nodesA[a+1].g - nodesA[a].g) + (nodesB[b+1].g - nodesB[b].g) + CN_AGENT_SIZE*2)
                if(check_conflict(Move(nodesA[a], nodesA[a+1]), Move(nodesB[b], nodesB[b+1]))){
                    return Conflict(pathA.agentID, pathB.agentID, Move(nodesA[a], nodesA[a+1]), Move(nodesB[b], nodesB[b+1]), std::min(nodesA[a].g, nodesB[b].g));
                }
        }
        else if(a == nodesA.size() - 1) // if agent A has already reached the goal
        {
            if(dist < (nodesB[b+1].g - nodesB[b].g) + CN_AGENT_SIZE*2)
                if(check_conflict(Move(nodesA[a].g, CN_INFINITY, nodesA[a].id, nodesA[a].id), Move(nodesB[b], nodesB[b+1]))){
                    return Conflict(pathA.agentID, pathB.agentID, Move(nodesA[a].g, CN_INFINITY, nodesA[a].id, nodesA[a].id), Move(nodesB[b], nodesB[b+1]), std::min(nodesA[a].g, nodesB[b].g));
                }
        }
        else if(b == nodesB.size() - 1) // if agent B has already reached the goal
        {
            if(dist < (nodesA[a+1].g - nodesA[a].g) + CN_AGENT_SIZE*2)
                if(check_conflict(Move(nodesA[a], nodesA[a+1]), Move(nodesB[b].g, CN_INFINITY, nodesB[b].id, nodesB[b].id))){
                    return Conflict(pathA.agentID, pathB.agentID, Move(nodesA[a], nodesA[a+1]), Move(nodesB[b].g, CN_INFINITY, nodesB[b].id, nodesB[b].id), std::min(nodesA[a].g, nodesB[b].g));
                }
        }
        if(a == nodesA.size() - 1)
            b++;
        else if(b == nodesB.size() - 1)
            a++;
        else if(fabs(nodesA[a+1].g - nodesB[b+1].g) < CN_EPSILON)
        {
            a++;
            b++;
        }
        else if(nodesA[a+1].g < nodesB[b+1].g)
            a++;
        else if(nodesB[b+1].g - CN_EPSILON < nodesA[a+1].g)
            b++;
    }
    return Conflict();
}

std::vector<Conflict> CBS::get_all_conflicts(const std::vector<sPath> &paths, int id)
{
    std::vector<Conflict> conflicts;
    //check all agents
    if(id < 0)
    {
        for(unsigned int i = 0; i < paths.size()-1; i++)
        {
            for(unsigned int j = i + 1; j < paths.size(); j++)
            {
                Conflict conflict = check_paths(paths[i], paths[j]);
                if(conflict.agent1 >= 0)
                    conflicts.push_back(conflict);
            }
        }
    }
    else
    {
        for(unsigned int i = 0; i < paths.size(); i++)
        {
            if(int(i) == id)
                continue;
            Conflict conflict = check_paths(paths[i], paths[id]);
            if(conflict.agent1 >= 0)
                conflicts.push_back(conflict);
        }
    }
    return conflicts;
}

double CBS::get_cost(CBS_Node node, int agent_id)
{
    while(node.parent != nullptr)
    {
        if(node.paths.begin()->agentID == agent_id)
            return node.paths.begin()->cost;
        node = *node.parent;
    }
    return node.paths.at(agent_id).cost;
}

std::vector<sPath> CBS::get_paths(CBS_Node *node, unsigned int agents_size)
{
    CBS_Node* curNode = node;
    std::vector<sPath> paths(agents_size);
    while(curNode->parent != nullptr)
    {
        if(paths.at(curNode->paths.begin()->agentID).cost < 0)
            paths.at(curNode->paths.begin()->agentID) = *curNode->paths.begin();
        curNode = curNode->parent;
    }
    for(unsigned int i = 0; i < agents_size; i++)
        if(paths.at(i).cost < 0)
            paths.at(i) = curNode->paths.at(i);
    return paths;
}
