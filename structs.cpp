#include "structs.h"
#include <iomanip>

bool Util::time_of_conflict(double& ctime, double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2, double precision)
{
    Vector2D A(m1i1, m1j1);
    Vector2D B(m2i1, m2j1);
    Vector2D VA((m1i2 - m1i1)/(m1t2 - m1t1), (m1j2 - m1j1)/(m1t2 - m1t1));
    Vector2D VB((m2i2 - m2i1)/(m2t2 - m2t1), (m2j2 - m2j1)/(m2t2 - m2t1));
    if(m2t1 > m1t1)
    {
        A += VA*(m2t1-m1t1);
        m1t1 = m2t1;
    }
    else if(m2t1 < m1t1)
    {
        B += VB*(m1t1 - m2t1);
        m2t1 = m1t1;
    }
    double r(2*CN_AGENT_SIZE);
    Vector2D w(B - A);
    double c(w*w - r*r);
    if(fless(c, precision))
    {
        ctime = m1t1 - precision; // currentlly colliding
        return true;
    }

    Vector2D v(VA - VB);
    double a(v*v);
    double b(w*v);
    double dscr(b*b - a*c);
    if(dscr - precision < 0) // parallel!
    {
        ctime = 0.0;
        return false;  // No collision
    }
    ctime = (b - sqrt(dscr))/a;
    return true; // Collision time could be in the past...
}

bool Util::check_conflict(double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2, double precision)
{
    Vector2D A(m1i1, m1j1);
    Vector2D B(m2i1, m2j1);
    Vector2D VA((m1i2 - m1i1)/(m1t2 - m1t1), (m1j2 - m1j1)/(m1t2 - m1t1));
    Vector2D VB((m2i2 - m2i1)/(m2t2 - m2t1), (m2j2 - m2j1)/(m2t2 - m2t1));
    if(m2t1 > m1t1)
    {
        A += VA*(m2t1-m1t1);
        m1t1 = m2t1;
    }
    else if(m2t1 < m1t1)
    {
        B += VB*(m1t1 - m2t1);
        m2t1 = m1t1;
    }
    double r(2*CN_AGENT_SIZE);
    Vector2D w(B - A);
    double c(w*w - r*r);
    if(c < 0)
        return true;

    Vector2D v(VA - VB);
    double a(v*v);
    double b(w*v);
    double dscr(b*b - a*c);
    if(dscr < -CN_PRECISION) // Less than 0
        return false;
    double ctime = (b - sqrt(dscr))/a;
    if(ctime > -CN_PRECISION && ctime < std::min(m2t2,m1t2) - m1t1 - precision)
        return true;
    return false;
}

std::pair<double,double> Util::safe_time(double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2, double precision)
{
    if (!check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
    {
        precision /= 2.0;
        double startTime(m1t1);
        double duration(m1t2 - m1t1);
        double delta(m2t2 - m1t1);
        while (delta > precision)
        {
            if (!check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
            {
                m1t1 += delta;
                m1t2 += delta;
            }
            else
            {
                m1t1 -= delta;
                m1t2 -= delta;
            }
            if (m1t1 > m2t2 + CN_EPSILON)
            {
                m1t1 = m2t2;
                m1t2 = m1t1 + duration;
                break;
            }
            delta /= 2.0;
        }

        if (delta < precision*2 && !check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
        {
            m1t1 = fmin(m1t1 + delta * 2, m2t2);
            m1t2 = m1t1 + duration;
        }
        return {startTime, m1t1};
    }
    return {CN_INFINITY, -CN_INFINITY};
}

std::pair<double,double> Util::conflict_time(double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2, double precision)
{
    if (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2, CN_EPSILON))
    {
        double startTime(m1t1);
        double duration(m1t2 - m1t1);
        double delta(m2t2 - m1t1);
        double precision_2(precision / 2);
        while (delta > precision_2)
        {
            if (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2, precision))
            {
                m1t1 += delta;
                m1t2 += delta;
            }
            else
            {
                m1t1 -= delta;
                m1t2 -= delta;
            }
            if (m1t1 > m2t2 + precision)
            {
                m1t1 = m2t2;
                m1t2 = m1t1 + duration;
                break;
            }
            delta /= 2.0;
        }
        //std::cout <<std::setprecision(12) << m1t1 << '\n';

        // Final check uses greater precision
        if (delta < precision && check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2, precision))
        {
            m1t1 = fmin(m1t1 + delta*2, m2t2);
            //std::cout << "now " << m1t1 << '\n';
            //m1t2 = m1t1 + duration;
        }
        //std::cout << startTime << ' ' << m1t1 << ' ' << (startTime-m1t1) << '\n';
        if(startTime < m1t1){
            return {startTime, m1t1};
        }else if(startTime-m1t1 < precision){
            return {m1t1, startTime};
        }//else{
       //     return {CN_INFINITY, -CN_INFINITY};
       // }
    }
   //std::cout << "Conflict " <<  (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2)) << '\n';
   //std::cout << "Conflict " <<  (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2,1e-8)) << '\n';
    return {CN_INFINITY, -CN_INFINITY};
}

void IntervalSet::operator+=(Interval const& ivl){
    // Extend existing intervals, or append
    if(intervals.empty())
    {
        intervals.push_back(ivl);
        return;
    }
    bool inserted(false);
    for (unsigned i(0); i < intervals.size(); ++i)
    {
        auto &iivl(intervals[i]);
        if (fgeq(iivl.first, ivl.first))
        {
            inserted = true;
            if (fleq(iivl.first, ivl.second))
            {
                iivl.first = ivl.first;
                if (fgreater(ivl.second, iivl.second))
                {
                    iivl.second = ivl.second;
                }
                if (i != 0 && fgeq(intervals[i - 1].second, ivl.first))// && fless(ivls[i - 1].second, iivl.second))
                {
                    intervals[i - 1].second = iivl.second;
                    intervals.erase(intervals.begin() + i);
                    --i;
                }
            }
            else
            {
                if (i != 0 && fgreater(intervals[i - 1].second, ivl.first) && fless(intervals[i - 1].second, ivl.second))
                {
                    intervals[i - 1].second = ivl.second;
                    break;
                }
                intervals.insert(intervals.begin() + i, ivl);
                ++i;
            }
            //break;
        }
    }
    if (fgeq(intervals.back().second, ivl.first) && fless(intervals.back().second, ivl.second))
    {
        intervals.back().second = ivl.second;
    }
    else if(!inserted && fgreater(ivl.first, intervals.back().second))
    {
        intervals.push_back(ivl);
    }
}

void IntervalSet::operator+=(Intervals const& ivl){
    for(auto const& i:ivl){
        *this += i;
    }
}
IntervalSet IntervalSet::operator+(Interval const& ivl)const{
    auto ivls(*this);
    ivls += ivl;
    return ivls;
}

IntervalSet IntervalSet::operator+(Intervals const& ivl)const{
    auto ivls(*this);
    for(auto const& i:ivl){
        ivls += i;
    }
    return ivls;
}

void IntervalSet::operator-=(Interval const& ivl){
    auto itr(intervals.begin());
    while(itr != intervals.end()){
        if(fgreater(ivl.first, itr->second)){
            ++itr;
            continue;
        }
        if (fleq(ivl.first, itr->first))
        {
            if (fgeq(ivl.second, itr->second))
            {
                ++itr;  // Unsafe interval is completely encapsulated by a safe_itr one.
                continue;
            }
            else
            {
                // ivls.emplace_back(safe_itr->second, itr->second);
                auto new_ivl(std::make_pair(ivl.second, itr->second));
                if (fless(ivl.first, new_ivl.second))
                {
                    new_ivl.second = ivl.first;
                }
                intervals.push_back(new_ivl);
                break;
            }
        }
        else
        {
            intervals.emplace_back(itr->first, ivl.first);
            if (fless(ivl.second, itr->second))
            {
                intervals.emplace_back(ivl.second, itr->second);
                break;
            }
            else
            {
                ++itr;
            }
        }
    }
}

void IntervalSet::operator-=(Intervals const& ivls){
    auto my_itr(intervals.begin());
    auto itr(ivls.begin());
    Intervals result;

    while(itr != ivls.end() || my_itr != intervals.end()){
        if(itr == ivls.end()){
            if(my_itr != intervals.end() && (result.empty() || !fequal(my_itr->second, result.back().second)))
            {
                result.push_back(*my_itr);
            }
            ++my_itr;
            continue;
        }
        if(my_itr == intervals.end()){
            break;
        }
        auto my_first(std::max(result.empty()?0.0:result.back().second, my_itr->first));
        if(fless(itr->second, my_first)){
            ++itr;
            continue;
        }
        if(fgreater(itr->first, my_itr->second)){
            ++my_itr;
            continue;
        }
        if (fleq(itr->first, my_first))
        {
            if (fgeq(itr->second, my_itr->second))
            {
                ++my_itr;  // Unsafe interval is completely encapsulated by a itr one.
                continue;
            }
            else
            {
                // intervals.emplace_back(itr->second, my_itr->second);
                auto new_ivl(std::make_pair(itr->second, my_itr->second));
                ++itr;
                if (itr != ivls.end() && fless(itr->first, new_ivl.second))
                {
                    new_ivl.second = itr->first;
                    if(fless(my_itr->second, itr->second))
                    {
                        ++my_itr;
                    }
                }
                result.push_back(new_ivl);
            }
        }
        else
        {
            result.emplace_back(my_first, itr->first);
            if (fless(itr->second, my_itr->second))
            {
                result.emplace_back(itr->second, my_itr->second);
                ++itr;
            }
            else
            {
                ++my_itr;
            }
        }
    }
    intervals = std::move(result);
}

IntervalSet IntervalSet::operator-(Interval const &ivl) const
{
    auto ivls(*this);
    ivls -= ivl;
    return ivls;
}

IntervalSet IntervalSet::operator-(Intervals const& ivl)const{
    auto ivls(*this);
    ivls -= ivl;
    return ivls;
}

void IntervalMap::add_unsafe(double f, Interval const &ivl)
{
    unsafe_intervals[to_index(f)] += ivl;
}

void IntervalMap::add_safe(double f, Interval const &ivl)
{
    safe_intervals[to_index(f)] += ivl;
}

void IntervalMap::add_interval(Interval const &ivl, Intervals& ivls)
{
    // Extend existing intervals, or append
    if(ivls.empty())
    {
        ivls.push_back(ivl);
        return;
    }
    bool inserted(false);
    for (unsigned i(0); i < ivls.size(); ++i)
    {
        auto &iivl(ivls[i]);
        if (fgreater(iivl.first, ivl.first))
        {
            inserted = true;
            if (fleq(iivl.first, ivl.second))
            {
                iivl.first = ivl.first;
                if (fgreater(ivl.second, iivl.second))
                {
                    iivl.second = ivl.second;
                }
                if (i != 0 && fgeq(ivls[i - 1].second, ivl.first))// && fless(ivls[i - 1].second, iivl.second))
                {
                    ivls[i - 1].second = iivl.second;
                    ivls.erase(ivls.begin() + i);
                }
            }
            else
            {
                if (i != 0 && fgreater(ivls[i - 1].second, ivl.first) && fless(ivls[i - 1].second, ivl.second))
                {
                    ivls[i - 1].second = ivl.second;
                    break;
                }
                ivls.insert(ivls.begin() + i, ivl);
            }
            break;
        }
    }
    if (fgeq(ivls.back().second, ivl.first) && fless(ivls.back().second, ivl.second))
    {
        ivls.back().second = ivl.second;
    }
    else if(!inserted && fgreater(ivl.first, ivls.back().second))
    {
        ivls.push_back(ivl);
    }
}

// Perform setminus operation unsafe \ safe
void IntervalMap::get(double f, Intervals& ivls)
{/*
    uint64_t ix(f / CN_EPSILON);
    auto& unsafe_ivls(unsafe_intervals[ix]);
    auto& safe_ivls(safe_intervals[ix]);
    auto unsafe_itr(unsafe_ivls.begin());
    auto safe_itr(safe_ivls.begin());

    while(safe_itr != safe_ivls.end() || unsafe_itr != unsafe_ivls.end()){
        if(safe_itr == safe_ivls.end()){
            if(unsafe_itr != unsafe_ivls.end() && (ivls.empty() || !fequal(unsafe_itr->second, ivls.back().second)))
            {
                ivls.push_back(*unsafe_itr);
            }
            ++unsafe_itr;
            continue;
        }
        if(unsafe_itr == unsafe_ivls.end()){
            break;
        }
        auto unsafe_first(std::max(ivls.empty()?0.0:ivls.back().second, unsafe_itr->first));
        if(fless(safe_itr->second, unsafe_first)){
            ++safe_itr;
            continue;
        }
        if(fgreater(safe_itr->first, unsafe_itr->second)){
            ++unsafe_itr;
            continue;
        }
        if (fleq(safe_itr->first, unsafe_first))
        {
            if (fgeq(safe_itr->second, unsafe_itr->second))
            {
                ++unsafe_itr;  // Unsafe interval is completely encapsulated by a safe_itr one.
                continue;
            }
            else
            {
                // ivls.emplace_back(safe_itr->second, unsafe_itr->second);
                auto new_ivl(std::make_pair(safe_itr->second, unsafe_itr->second));
                ++safe_itr;
                if (safe_itr != safe_ivls.end() && fless(safe_itr->first, new_ivl.second))
                {
                    new_ivl.second = safe_itr->first;
                    if(fless(unsafe_itr->second, safe_itr->second))
                    {
                        ++unsafe_itr;
                    }
                }
                ivls.push_back(new_ivl);
            }
        }
        else
        {
            ivls.emplace_back(unsafe_first, safe_itr->first);
            if (fless(safe_itr->second, unsafe_itr->second))
            {
                ivls.emplace_back(safe_itr->second, unsafe_itr->second);
                ++safe_itr;
            }
            else
            {
                ++unsafe_itr;
            }
        }
    }
*/
}

uint64_t NodePair::hash(int size, double last_constraint, std::array<std::map<int,std::vector<double>>,2>& ids)const
{
    // No duplicate detection if inside the constraint range
    if (fless(std::min(nodes[0].g, nodes[1].g), last_constraint))
    {
        return nodes[0].hash(size) + 0xffffffff * uint64_t(nodes[1].hash(size)) + 0x1000000000000000 * uint64_t(feasible);
    }
    auto rel_time(nodes[0].g - nodes[1].g);
    // If they are at the same time, just use the ids
    if (fequal(rel_time, 0.0))
    {
        return nodes[0].id + 0xffffffff * uint64_t(nodes[1].id) + 0x1000000000000000 * uint64_t(feasible);
    }

    // Get the interval id of the move with larger time/cost
    if (fgreater(rel_time, 0))
    {
        int iid(-1);
        auto ref(ids[0].find(nodes[0].id));
        if (ref == ids[0].end())
        {
            ids[0][nodes[0].id].push_back(rel_time);
            iid = 0;
        }
        else
        {
            for (unsigned i(0); i < ref->second.size(); ++i)
            {
                if (fequal(rel_time, ref->second[i]))
                {
                    iid = i;
                    break;
                }
            }
        }
        if (iid == -1)
        {
            iid = ids[0][nodes[0].id].size();
            ids[0][nodes[0].id].push_back(rel_time);
        }
        return nodes[0].id + iid * size + 0xffffffff * uint64_t(nodes[1].id) + 0x1000000000000000 * uint64_t(feasible);
    }
    int iid(-1);
    auto ref(ids[1].find(nodes[1].id));
    if (ref == ids[1].end())
    {
        ids[1][nodes[1].id].push_back(-rel_time);
        iid = 0;
    }
    else
    {
        for (unsigned i(0); i < ref->second.size(); ++i)
        {
            if (fequal(-rel_time, ref->second[i]))
            {
                iid = i;
                break;
            }
        }
    }
    if (iid == -1)
    {
        iid = ids[1][nodes[1].id].size();
        ids[1][nodes[1].id].push_back(-rel_time);
    }
    return nodes[0].id + 0xffffffff * uint64_t(nodes[1].id + iid * size) + 0x1000000000000000 * uint64_t(feasible);
}