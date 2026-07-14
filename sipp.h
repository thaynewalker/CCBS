#ifndef SIPP_H
#define SIPP_H
#include "structs.h"
#include "FPUtil.h"
#include "map.h"
#include "heuristic.h"
#include <unordered_map>
#include <tuple>
#include <map>
#include <set>
struct cmp
{
    bool operator()(Node const &a, Node const &b) const { return fequal(a.f, b.f) ? fgreater(a.g, b.g) : fless(a.f, b.f); }
};

struct Record{
    Record(double _g, bool v, TrdSet* l):g(_g),visited(v),trdList(l){}
    double g;
    bool visited;
    TrdSet* trdList;
};

class SIPP
{
public:

    SIPP()  {}
    ~SIPP() {}
    Path find_path(Agent const &agent, const Map &map,
                   std::list<Constraint> const &cons,
                   TRDConstraintSet const &trds,
                   Heuristic &h_values,
                   double ub);

  private:
    Agent agent;
    std::vector<Path> find_partial_path(std::vector<Node> const& starts, std::vector<Node> const& goals, const Map &map, Heuristic &h_values, double max_f = CN_INFINITY);
    void append(Path& result, Path const& part);
    void find_successors(Node const& curNode, const Map &map, std::list<Node> &succs, Heuristic &h_values, Node const& goal);
    void add_open(Node const& newNode);
    Node find_min();
    std::vector<Node> const& reconstruct_path(Node curNode);
    void make_constraints(std::list<Constraint> const& cons);
    void clear();
    void add_collision_interval(int id, std::pair<double, double> const& interval);
    void add_move_constraint(Move const& move);
    //std::vector<Node> get_endpoints(int node_id, double node_i, double node_j, double t1, double t2);
    void get_endpoints(int node_id, double node_i, double node_j, double t1, double t2, std::vector<Node>& nodes, bool first=false, bool last=false);
    double check_endpoint(Node start, Node const& goal);

    std::unordered_map<int, TrdSet> trdLists; // Set of all trd lists (so that children can reference their parent's list.)
    std::unordered_map<int, Node> close;
    //std::list<Node> open;
    std::multiset<Node,cmp> open;
    std::unordered_map<int, Record> visited; // GCost and trd list of each visited node.
    std::map<std::pair<int, int>, std::vector<Move>> constraints;//stores sets of constraints associated with moves
    TRDConstraintSet trd_constraints;//stores sets of time intervals and offsets for TRDs
    std::unordered_map<int, std::vector<std::pair<double, double>>> collision_intervals;//stores sets of collision intervals associated with cells
    std::vector<Move> landmarks;
    Path path;
};

#endif // SIPP_H
