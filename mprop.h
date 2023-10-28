#ifndef MProp_H
#define MProp_H
#include "structs.h"
#include "map.h"
#include "heuristic.h"
#include "sorted_vector.h"
#include "config.h"
#include <unordered_map>
#include <map>
#include <set>
#include <array>
#include <deque>

struct cmp1
{
    bool operator()(NodePair const &a, NodePair const &b) const { return fequal(a.f, b.f) ? fgreater(a.g, b.g) : fless(a.f, b.f); }
};

class MProp
{
public:

    MProp()  {}
    ~MProp() {}
    void pairwise_constraint_search(Agent const &agent1,
                                    Agent const &agent2,
                                    Map const &map,
                                    std::list<Constraint> const &cons1,
                                    std::list<Constraint> const &cons2,
                                    sPath const &path1,
                                    sPath const &path2,
                                    double ub1,
                                    double ub2,
                                    Heuristic &h_values,
                                    double prec,
                                    std::array<std::list<Constraint>, 2>& new_constraints);

private:
    void joint_product(std::array<std::vector<Node>, 2> &v, NodePair const* parent, Map const& map, std::vector<NodePair> &s, NodePair const& goal);
    void joint_successors(NodePair const& v, Map const& map, std::vector<NodePair> &s, Heuristic const& h_values, NodePair const& goal);
    void find_successors(Node const& curNode, const Map &map, std::vector<Node> &succs, Heuristic const& h_values, Node const& goal, int agent_index) const;
    void add_open(NodePair const& newNode);
    NodePair find_min();
    void reconstruct_path(NodePair const& curNode, std::array<Path,2>& path, Map const& map);
    void make_constraints(std::list<Constraint> const& cons, int agent_index);
    void clear();
    void add_collision_interval(int id, std::pair<double, double> interval, int agent_index);
    void add_move_constraint(Move const& move, int agent_index);
    void set_landmark_hcosts(sPath const& path, Map const& map, int a);
    bool conf_ivls_contains(double ivl, unsigned id, unsigned a)const;

    std::array<std::vector<double>,2> landmark_hcosts;
    std::array<std::vector<double>,2> landmark_costs;
    std::array<Agent,2> agent;
    std::unordered_map<uint64_t, NodePair> close;
    std::multiset<NodePair,cmp1> open;
    std::unordered_map<uint64_t, std::pair<double, bool>> visited;
    std::array<std::map<std::pair<int, int>, std::vector<Move>>,2> constraints;//stores sets of constraints associated with moves
    std::array<std::unordered_map<int, std::vector<std::pair<double, double>>>,2> collision_intervals;//stores sets of collision intervals associated with cells
    std::array<std::vector<Move>,2> landmarks;
    Path path;
    std::array<std::vector<sorted_vector<std::pair<double, unsigned>, true>>,2> ids;
    std::array<std::set<uint64_t>,2> validivls;
    //intervals[agent][action_id][f-cost][unsafe intervals...]
    std::array<std::deque<std::pair<std::array<double,5>,Move>>, 2> intervals;
    //std::array<std::deque<std::pair<std::array<double,5>, Move>>, 2> intervals;
    std::array<std::unordered_map<uint64_t, unsigned>, 2> ivix;
    double precision;
    std::array<std::map<int,std::vector<double>>,2> conf_ivls;
    std::array<double, 2> ub;
    double last_time; // time of last constraint for these agents.
};

#endif // MProp_H
