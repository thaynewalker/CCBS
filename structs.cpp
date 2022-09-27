#include "structs.h"

bool Util::check_conflict(double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2)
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
    if(dscr - CN_EPSILON < 0)
        return false;
    double ctime = (b - sqrt(dscr))/a;
    if(ctime > -CN_EPSILON && ctime < std::min(m2t2,m1t2) - m1t1 + CN_EPSILON)
        return true;
    return false;
}

std::pair<double,double> Util::conflict_time(double m1i1, double m1j1, double m1i2, double m1j2, double m1t1, double m1t2,
    double m2i1, double m2j1, double m2i2, double m2j2, double m2t1, double m2t2, double precision)
{
    if (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
    {
        precision /= 2.0;
        double startTime(m1t1);
        double duration(m1t2 - m1t1);
        double delta(m2t2 - m1t1);
        while (delta > precision)
        {
            if (check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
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

        if (delta < precision + CN_EPSILON && check_conflict(m1i1, m1j1, m1i2, m1j2, m1t1, m1t2, m2i1, m2j1, m2i2, m2j2, m2t1, m2t2))
        {
            m1t1 = fmin(m1t1 + delta * 2, m2t2);
            m1t2 = m1t1 + duration;
        }
        return {startTime, m1t1};
    }
    return {CN_INFINITY, -CN_INFINITY};
}
