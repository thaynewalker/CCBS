#include <iostream>
#include <fstream>
#include "map.h"
#include "task.h"
#include "cbs.h"
#include "xml_logger.h"

int main(int argc, const char *argv[])
{
    for(auto i(0); i<argc; ++i)
    {std::cout << argv[i] << ' ';}
    std::cout << '\n';
    if(argc > 2)
    {
        Config config;
        if(argc > 3)
        {
            config.getConfig(argv[3]);
        }
        int k(-1);
        if (argc > 4)
        {
            k = atoi(argv[4]);
        }
        Map map = Map(config.agent_size, config.connectdness);
        map.get_map(argv[1]);
        //map.print_map();
        Task task;
        if(!task.get_task(argv[2],k,&map)){
            return 2;
        }
        if(map.is_roadmap())
        {
            task.make_ij(map);
        }
        else
        {
            task.make_ids(map.get_width());
        }
        CBS cbs;
        Solution solution = cbs.find_solution(map, task, config);
        //auto new_conflicts = cbs.get_all_conflicts(solution.paths);
        //if(solution.found && new_conflicts.size())std::cout << "INVALID: There are " << new_conflicts.size() << " conflicts\n";
        //XML_logger logger;
        auto found = solution.found?"true":"false";
        //std::cout << "Agents: " << solution.paths.size()
                  //<< "\nSoulution found: " << found
                  //<< "\nRuntime: " << solution.time.count()
                  //<< "\nMakespan: " << solution.makespan
                  //<< "\nFlowtime: " << solution.flowtime
                  //<< "\nInitial Cost: " << solution.init_cost
                  //<< "\nDisjoint Splits: " << solution.dj_used
                  //<< "\nBypasses: " << solution.bp_used
                  //<< "\nBicliques: " << solution.bc_used
                  //<< "\nCollision Checking Time: " << solution.check_time
                  //<< "\nHL expanded: " << solution.high_level_expanded
                  //<< "\nLL searches: " << solution.low_level_expansions
                  //<< "\nLL expanded(avg): " << solution.low_level_expanded << std::endl;
        std::cout << solution.paths.size()
                  << ',' << found
                  << ',' << solution.time.count()
                  << ',' << solution.makespan
                  << ',' << solution.flowtime
                  << ',' << solution.init_cost
                  << ',' << solution.dj_used
                  << ',' << solution.bp_used
                  << ',' << solution.bc_used
                  << ',' << solution.check_time
                  << ',' << solution.high_level_expanded
                  << ',' << solution.low_level_expansions
                  << ',' << solution.low_level_expanded
                  << ',' << solution.bc_third_party_used << std::endl;

        /*std::cerr << "p=[\n";
        for(auto const& s:solution.paths){
            std::cerr << "[";
        for(auto const& n:s.nodes){
            std::cerr << '[' << map.get_i(n.id) << ',' << map.get_j(n.id) << ',' << n.g << "],";
        }
            std::cerr << "],\n";
        }
        std::cerr << "]";*/
        //logger.get_log(argv[2]);
        //logger.write_to_log_summary(solution);
        //logger.write_to_log_path(solution, map);
        //logger.save_log();
        if(solution.found){
            return 0;
        }else{
            return 1; // Signifies failure to find in time limit
        }
    }
    else
    {
        std::cout<<"Error! Not enough input parameters are specified!\n";
        return -1; // config error
    }
    return 0;
}
