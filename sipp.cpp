#include "sipp.h"

void SIPP::clear()
{
    open.clear();
    close.clear();
    collision_intervals.clear();
    landmarks.clear();
    trd_constraints.clear();
    constraints.clear();
    visited.clear();
    path.cost = -1;
}

void SIPP::find_successors(Node const& curNode, const Map &map, std::list<Node> &succs, Heuristic &h_values, Node const& goal)
{
    auto cur_hash(curNode.hash(map.get_size()));
    auto curr_details(visited.find(cur_hash));
    Node newNode;
    auto const& valid_moves = map.get_valid_moves(curNode.id);
    for(auto move : valid_moves)
    {
        newNode.i = move.i;
        newNode.j = move.j;
        newNode.id = move.id;
        double cost = Util::distance(curNode, newNode);
        newNode.g = curNode.g + cost;
        std::vector<std::pair<double, double>> intervals;
        auto colls_it = collision_intervals.find(newNode.id);
        if(colls_it != collision_intervals.end())
        {
            std::pair<double, double> interval = {0, CN_INFINITY};
            for(unsigned int i = 0; i < colls_it->second.size(); i++)
            {
                interval.second = colls_it->second[i].first;
                intervals.push_back(interval);
                interval.first = colls_it->second[i].second;
            }
            interval.second = CN_INFINITY;
            intervals.push_back(interval);
        }
        else
        {
            intervals.emplace_back(0, CN_INFINITY);
        }
        auto cons_it = constraints.find({curNode.id, newNode.id});
        int id(0);
        for(auto interval: intervals)
        {
            newNode.interval_id = id; // Needed for computing hash
            id++;
            auto hash(newNode.hash(map.get_size()));
            auto it = visited.find(hash);
            if(it != visited.end())
            {
                if(it->second.visited)
                {
                    continue;
                }
            }
            if(interval.second < newNode.g)
            {
                continue;
            }
            if(interval.first > newNode.g)
            {
                newNode.g = interval.first;
            }
            if(cons_it != constraints.end())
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
            // Prune this node if it is a temporally-relative duplicate.
            auto ptr(curr_details->second.trdList);
            if (ptr) {
              bool match(false);
              for (auto const &trd : *ptr) {
                if (hash == trd.first &&
                     (trd.second - newNode.g) < CN_EPSILON) {
                  match = true;
                  break; // This is a temporally-relative duplicate! Skip!
                }
              }
              if (match)
                continue;
            }
            static std::set<Trd> trd_matches;
            trd_matches.clear();
            for(auto const& trdc: trd_constraints){
                if(trdc.interval.first <= newNode.g && trdc.interval.second >= newNode.g) {
                    trd_matches.emplace(hash, curNode.g + trdc.offset);
                }
            }
            if(it != visited.end())
            {
                if(it->second.g - CN_EPSILON < newNode.g)
                {
                    continue;
                }
                else if(fabs(it->second.g - newNode.g) < CN_EPSILON && it->second.trdList)
                { // Tie break toward smaller trdlist
                  if (curr_details->second.trdList &&
                      it->second.trdList->size() <
                          trd_matches.size() +
                              curr_details->second.trdList->size())
                  {
                    continue;
                  }
                }

                it->second.g = newNode.g;
                TrdSet* ptr(curr_details->second.trdList);
                if (trd_matches.size()) {
                  if (curr_details->second.trdList) {
                    // Append to inherited TRDs
                    trd_matches.insert(curr_details->second.trdList->begin(),
                                       curr_details->second.trdList->end());
                  }
                  trdLists[hash] = trd_matches;
                  ptr = &trdLists[hash];
                }
                it->second.trdList = ptr;
            }
            else
            {
                TrdSet* ptr(curr_details->second.trdList);
                if (trd_matches.size()) {
                  if (ptr) {
                    // Append to inherited TRDs
                    trd_matches.insert(curr_details->second.trdList->begin(),
                                       curr_details->second.trdList->end());
                  }
                  trdLists[hash] = trd_matches;
                  ptr = &trdLists[hash];
                }
                visited.emplace(hash, Record(newNode.g, false, ptr));
            }

            if(goal.id == agent.goal_id) //perfect heuristic is known
            {
                newNode.f = newNode.g + h_values.get_value(newNode.id, agent.id);
            }
            else
            {
                double h = Util::distance(goal,newNode);//sqrt(pow(goal.i - newNode.i, 2) + pow(goal.j - newNode.j, 2));
                for(unsigned int i = 0; i < h_values.get_size(); i++) //differential heuristic with pivots placed to agents goals
                {
                    h = std::max(h, fabs(h_values.get_value(newNode.id, i) - h_values.get_value(goal.id, i)));
                }
                newNode.f = newNode.g + h;
            }
            succs.push_back(newNode);
        }
    }
}

Node SIPP::find_min()
{
    Node min = *open.begin();
    open.erase(open.begin());
    return min;
}

// TODO: binary search!!!
void SIPP::add_open(Node const& newNode)
{
    /*if (open.empty() || open.back().f - CN_EPSILON < newNode.f)
    {
        open.push_back(newNode);
        return;
    }
    for(auto iter = open.begin(); iter != open.end(); ++iter)
    {
        if(iter->f > newNode.f + CN_EPSILON) // if newNode.f has lower f-value
        {
            open.emplace(iter, newNode);
            return;
        }
        else if(fabs(iter->f - newNode.f) < CN_EPSILON && newNode.g + CN_EPSILON > iter->g) // if f-values are equal, compare g-values
        {
            open.emplace(iter, newNode);
            return;
        }
    }
    open.push_back(newNode);
    return;*/
    open.insert(newNode);
}

std::vector<Node> const& SIPP::reconstruct_path(Node curNode)
{
    path.nodes.clear();
    if(curNode.parent != nullptr)
    do
    {
        path.nodes.insert(path.nodes.begin(), curNode);
        curNode = *curNode.parent;
    }
    while(curNode.parent != nullptr);
    path.nodes.insert(path.nodes.begin(), curNode);
    for(unsigned int i = 0; i < path.nodes.size(); i++)
    {
        unsigned int j = i + 1;
        if(j == path.nodes.size())
            break;
        if(fabs(path.nodes[j].g - path.nodes[i].g - Util::distance(path.nodes[j], path.nodes[i])) > CN_EPSILON)
        {
            // Construct a wait action to account for arriving at a node later.
            Node add = path.nodes[i];
            add.g = path.nodes[j].g - Util::distance(path.nodes[j], path.nodes[i]);
            path.nodes.emplace(path.nodes.begin() + j, add);
        }
    }
    return path.nodes;
}

void SIPP::add_collision_interval(int id, std::pair<double, double> const& interval)
{
    std::vector<std::pair<double, double>> intervals(0);
    if(collision_intervals.count(id) == 0)
        collision_intervals.insert({id, {interval}});
    else
        collision_intervals[id].push_back(interval);
    std::sort(collision_intervals[id].begin(), collision_intervals[id].end());
    for(unsigned int i = 0; i + 1 < collision_intervals[id].size(); i++)
        if(collision_intervals[id][i].second + CN_EPSILON > collision_intervals[id][i+1].first)
        {
            collision_intervals[id][i].second = collision_intervals[id][i+1].second;
            collision_intervals[id].erase(collision_intervals[id].begin() + i + 1);
            i--;
        }
}

void SIPP::add_move_constraint(Move const& move)
{
    std::vector<Move> m_cons(0);
    auto move_id(std::make_pair(move.id1, move.id2));
    if(constraints.count(move_id) == 0)
        constraints.insert({move_id, {move}});
    else
    {
        m_cons = constraints.at(move_id);
        bool inserted(false);
        for(unsigned int i = 0; i < m_cons.size(); i++)
        {
            if(inserted)
                break;
            if(fgreater(m_cons[i].t1, move.t1))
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
        constraints.at(move_id) = m_cons;
    }
}

void SIPP::make_constraints(std::list<Constraint> const& cons)
{
    for(auto const& con : cons)
    {
        if(con.positive == false)
        {
            if(con.id1 == con.id2) // wait constraint
                add_collision_interval(con.id1, std::make_pair(con.t1, con.t2));
            else
                add_move_constraint(Move(con));
        }
        else
        {
            bool inserted = false;
            for(unsigned int i = 0; i < landmarks.size(); i++)
                if(landmarks[i].t1 > con.t1)
                {
                    landmarks.insert(landmarks.begin() + i, Move(con.t1, con.t2, con.id1, con.id2));
                    inserted = true;
                    break;
                }
            if(!inserted)
                landmarks.emplace_back(con.t1, con.t2, con.id1, con.id2);
        }
    }
}

void SIPP::append(Path& result, Path const& part)
{
    result.nodes.insert(result.nodes.end(),part.nodes.begin()+1, part.nodes.end());
}

std::vector<Path> SIPP::find_partial_path(std::vector<Node> const& starts, std::vector<Node> const& goals, const Map &map, Heuristic &h_values, double max_f)
{
    open.clear();
    close.clear();
    path.cost = -1;
    visited.clear();
    std::vector<Path> paths(goals.size());
    int pathFound(0);
    for(auto s:starts)
    {
        // Check if this start node violates a constraint.
        auto colls_it = collision_intervals.find(s.id);
        bool keep(true);
        if(colls_it != collision_intervals.end())
        {
            for(unsigned int i = 0; i < colls_it->second.size(); i++)
            {
              if (fgeq(s.g, colls_it->second[i].first) &&
                  fleq(s.g, colls_it->second[i].second)) {
                keep = false;
                break;
              }
            }
        }
        if (keep) {
          s.parent = nullptr;
          open.insert(s);
          visited.emplace(s.hash(map.get_size()), Record(s.g, false, nullptr));
        }
    }
    Node curNode;
    while(!open.empty())
    {
        curNode = find_min();
        auto v = visited.find(curNode.hash(map.get_size()));
        if(v->second.visited)
            continue;
        v->second.visited = true;
        auto parent = &close.emplace(curNode.hash(map.get_size()), curNode).first->second;
        if(curNode.id == goals[0].id)
        {
            for(unsigned int i = 0; i < goals.size(); i++)
                if(curNode.g - CN_EPSILON < goals[i].interval.second && goals[i].interval.first - CN_EPSILON < curNode.interval.second)
                {
                    paths[i].nodes = reconstruct_path(curNode);
                    if(paths[i].nodes.back().g < goals[i].interval.first)
                    {
                        curNode.g = goals[i].interval.first;
                        paths[i].nodes.push_back(curNode);
                    }
                    paths[i].cost = curNode.g;
                    paths[i].expanded = int(close.size());
                    pathFound++;
                }
            if(pathFound == int(goals.size()))
                return paths;
        }
        static std::list<Node> succs;
        succs.clear();
        find_successors(curNode, map, succs, h_values, Node(goals[0].id, 0, 0, goals[0].i, goals[0].j));
        std::list<Node>::iterator it = succs.begin();
        while(it != succs.end())
        {
            if(it->f > max_f)
            {
                it++;
                continue;
            }
            it->parent = parent;
            add_open(*it);
            it++;
        }
    }
    return paths;
}

void SIPP::get_endpoints(int node_id, double node_i, double node_j, double t1, double t2, std::vector<Node>& nodes, bool first, bool last)
{
    nodes.clear();
    nodes.emplace_back(node_id, 0, 0, node_i, node_j, nullptr, t1, t2);
    if(collision_intervals[node_id].empty())
    {
        return;
    }
    else
    {
        for(unsigned int k = 0; k < collision_intervals[node_id].size(); k++)
        {
            unsigned int i(0);
            while(i < nodes.size())
            {
                Node n = nodes[i];
                auto c = collision_intervals[node_id][k];
                bool changed = false;
                if(c.first - CN_EPSILON < n.interval.first && c.second + CN_EPSILON > n.interval.second)
                {
                    nodes.erase(nodes.begin() + i);
                    changed = true;
                }
                else if(c.first - CN_EPSILON < n.interval.first && c.second > n.interval.first)
                {
                    nodes[i].interval.first = c.second;
                    changed = true;
                }
                else if(c.first - CN_EPSILON > n.interval.first && c.second + CN_EPSILON < n.interval.second)
                {
                    nodes[i].interval.second = c.first;
                    nodes.insert(nodes.begin() + i + 1, Node(node_id, 0, 0, node_i, node_j, nullptr, c.second, n.interval.second));
                    changed = true;
                }
                else if(c.first < n.interval.second && c.second + CN_EPSILON > n.interval.second)
                {
                    nodes[i].interval.second = c.first;
                    changed = true;
                }
                if(changed)
                {
                    i = -1;
                    k = 0;
                }
                i++;
                //std::cout << "i " << i << " nodes " << nodes.size() << "\n";
            }
        }
    }
    if(first)
    {
        nodes.resize(1);
    } else if(last){
        nodes.front() = nodes.back();
        nodes.resize(1);
    }
    return;
}

double SIPP::check_endpoint(Node start, Node const& goal)
{
    double cost = Util::distance(start,goal);//sqrt(pow(start.i - goal.i, 2) + pow(start.j - goal.j, 2));
    if(start.g + cost < goal.interval.first)
        start.g = goal.interval.first - cost;
    if(constraints.count({start.id, goal.id}) != 0)
    {
        auto it = constraints.find({start.id, goal.id});
        for(unsigned int i = 0; i < it->second.size(); i++)
            if(start.g + CN_EPSILON > it->second[i].t1 && start.g < it->second[i].t2)
                start.g = it->second[i].t2;
    }
    if(start.g > start.interval.second || start.g + cost > goal.interval.second)
        return CN_INFINITY;
    else
        return start.g + cost;
}

Path SIPP::find_path(Agent const &agent, const Map &map,
                     std::list<Constraint> const &cons,
                     TRDConstraintSet const &trds,
                     Heuristic &h_values,
                     double ub) {
  this->clear();
  this->agent = agent;
  trd_constraints = std::move(trds);
  make_constraints(cons);

  static std::vector<Node> starts, goals;
  starts.clear();
  goals.clear();
  static std::vector<Path> parts, results, new_results;
  parts.clear();
  results.clear();
  new_results.clear();
  Path result;
  int expanded(0);
  if (!landmarks.empty()) {
    for (unsigned int i = 0; i <= landmarks.size(); i++) {
      if (i == 0) {
        get_endpoints(agent.start_id, agent.start_i, agent.start_j, 0,
                      CN_INFINITY, starts, true); // first endpoint
        get_endpoints(landmarks[i].id1, map.get_i(landmarks[i].id1),
                      map.get_j(landmarks[i].id1), landmarks[i].t1,
                      landmarks[i].t2, goals);
      } else {
        starts.clear();
        for (auto p : results) {
          starts.push_back(p.nodes.back());
        }
        if (i == landmarks.size()) // Final goal
        {
          get_endpoints(agent.goal_id, agent.goal_i, agent.goal_j, 0,
                        CN_INFINITY, goals, false, true);
          for (auto &g : goals) {
            g.interval.second = ub;
          }
        } else {
          get_endpoints(landmarks[i].id1, map.get_i(landmarks[i].id1),
                        map.get_j(landmarks[i].id1), landmarks[i].t1,
                        landmarks[i].t2, goals);
        }
      }
      if (goals.empty()) {
        return Path();
      }
      parts = find_partial_path(starts, goals, map, h_values,
                                goals.back().interval.second);
      expanded += int(close.size());
      new_results.clear();
      if (i == 0) {
        for (unsigned int k = 0; k < parts.size(); k++) {
          if (parts[k].nodes.empty())
            continue;
          new_results.push_back(parts[k]);
        }
      }
      for (unsigned int k = 0; k < parts.size(); k++) {
        for (unsigned int j = 0; j < results.size(); j++) {
          if (parts[k].nodes.empty()) {
            continue;
          }
          if (fabs(parts[k].nodes[0].interval.first -
                   results[j].nodes.back().interval.first) < CN_EPSILON &&
              fabs(parts[k].nodes[0].interval.second -
                   results[j].nodes.back().interval.second) < CN_EPSILON) {
            new_results.push_back(results[j]);
            append(new_results.back(), parts[k]);
          }
        }
      }
      results = new_results;
      if (results.empty()) {
        return Path();
      }
      if (i < landmarks.size()) {
        starts.clear();
        for (auto p : results) {
          starts.push_back(p.nodes.back());
        }
        double offset = sqrt(
            pow(map.get_i(landmarks[i].id1) - map.get_i(landmarks[i].id2), 2) +
            pow(map.get_j(landmarks[i].id1) - map.get_j(landmarks[i].id2), 2));
        get_endpoints(landmarks[i].id2, map.get_i(landmarks[i].id2),
                      map.get_j(landmarks[i].id2), landmarks[i].t1 + offset,
                      landmarks[i].t2 + offset, goals);
        if (goals.empty()) {
          return Path();
        }
        new_results.clear();
        for (unsigned int k = 0; k < goals.size(); k++) {
          double best_g(CN_INFINITY);
          int best_start_id = -1;
          for (unsigned int j = 0; j < starts.size(); j++) {
            double g = check_endpoint(starts[j], goals[k]);
            if (g < best_g) {
              best_start_id = j;
              best_g = g;
            }
          }
          if (best_start_id >= 0) {
            goals[k].g = best_g;
            if (collision_intervals[goals[k].id].empty()) {
              goals[k].interval.second = CN_INFINITY;
            } else {
              for (auto c : collision_intervals[goals[k].id]) {
                if (goals[k].g < c.first) {
                  goals[k].interval.second = c.first;
                  break;
                }
              }
            }
            new_results.push_back(results[best_start_id]);
            if (goals[k].g - starts[best_start_id].g > offset + CN_EPSILON) {
              new_results.back().nodes.push_back(
                  new_results.back().nodes.back());
              new_results.back().nodes.back().g = goals[k].g - offset;
            }
            new_results.back().nodes.push_back(goals[k]);
          }
        }

        results = new_results;
        if (results.empty())
          return Path();
      }
    }
    result = results[0];
  } else {
    get_endpoints(agent.start_id, agent.start_i, agent.start_j, 0, CN_INFINITY,
                  starts, true);
    get_endpoints(agent.goal_id, agent.goal_i, agent.goal_j, 0, CN_INFINITY,
                  goals, false, true);
    parts = find_partial_path(starts, goals, map, h_values);
    expanded = int(close.size());
    if (parts[0].cost < 0) {
      return Path();
    }
    result = parts[0];
  }
  result.nodes.shrink_to_fit();
  result.cost = result.nodes.back().g;
  result.agentID = agent.id;
  result.expanded = expanded;
  return result;
}
