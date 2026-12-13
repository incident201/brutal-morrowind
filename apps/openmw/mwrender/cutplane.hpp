#ifndef OPENMW_MWRENDER_CUTPLANE_H
#define OPENMW_MWRENDER_CUTPLANE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

#include <osg/Vec3f>

namespace MWRender
{
    // One draw per joint, including the two shins when cut together. Failed
    // attempts reduce the perturbation without rolling another combat event.
    struct CutVariation
    {
        float height, x, y;

        static CutVariation sample(unsigned seed, unsigned bit)
        {
            std::seed_seq sequence{ seed, bit };
            std::minstd_rand source(sequence);
            std::uniform_real_distribution<float> unit(-1.f, 1.f);
            CutVariation result{ unit(source), unit(source), unit(source) };
            const float length = std::hypot(result.x, result.y);
            if (length > 1.f)
            {
                result.x /= length;
                result.y /= length;
            }
            return result;
        }

        osg::Vec3f tilt(const osg::Vec3f& axis, const osg::Vec3f& reference, float slope) const
        {
            osg::Vec3f u = axis ^ reference;
            if (u.normalize() < .001f)
            {
                u = axis ^ (std::abs(axis.z()) > .8f ? osg::Vec3f(1, 0, 0) : osg::Vec3f(0, 0, 1));
                u.normalize();
            }
            osg::Vec3f normal = axis + (u * x + (axis ^ u) * y) * slope;
            normal.normalize();
            return normal;
        }

        struct Shaft
        {
            osg::Vec3f pivot, axis;
            float length;
        };

        // A single swing has one plane in world space. Pass it through
        // corresponding points on both shins. Its normal is perpendicular
        // to the line joining them, leaving just one free angle of tilt.
        // The feet of a fallen actor can be on opposite sides of this plane.
        bool paired(const Shaft& left, const Shaft& right, float fraction, float slope,
            std::array<osg::Vec3f, 2>& normals, std::array<float, 2>& distances) const
        {
            const osg::Vec3f a = left.pivot + left.axis * (left.length * fraction);
            const osg::Vec3f b = right.pivot + right.axis * (right.length * fraction);
            osg::Vec3f line = b - a;
            if (line.normalize() < .001f)
                return false;
            osg::Vec3f l = left.axis - line * (left.axis * line);
            osg::Vec3f r = right.axis - line * (right.axis * line);
            if (l.normalize() < .01f || r.normalize() < .01f)
                return false;
            // Keep both normals facing distally. A sharply folded pair can
            // intersect the same plane from opposite directions.
            const float sign = l * r < -.6f ? -1.f : 1.f;
            osg::Vec3f n = l + r * sign;
            n.normalize();
            n += (line ^ n) * (slope * x);
            n.normalize();
            normals = { n, n * sign };
            if (normals[0] * left.axis < .01f || normals[1] * right.axis < .01f)
                return false;
            distances = { (a - left.pivot) * normals[0], (a - right.pivot) * normals[1] };
            return true;
        }
    };
}

#endif
