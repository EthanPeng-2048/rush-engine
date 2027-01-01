//--------------------------------------------------------------------------------------------------
/**
@file	rpcContactSolver.cpp

@author	Randy Gaul
@date	10/10/2014

	Copyright (c) 2014 Randy Gaul http://www.randygaul.net

	This software is provided 'as-is', without any express or implied
	warranty. In no event will the authors be held liable for any damages
	arising from the use of this software.

	Permission is granted to anyone to use this software for any purpose,
	including commercial applications, and to alter it and redistribute it
	freely, subject to the following restrictions:
	  1. The origin of this software must not be misrepresented; you must not
	     claim that you wrote the original software. If you use this software
	     in a product, an acknowledgment in the product documentation would be
	     appreciated but is not required.
	  2. Altered source versions must be plainly marked as such, and must not
	     be misrepresented as being the original software.
	  3. This notice may not be removed or altered from any source distribution.
*/
//--------------------------------------------------------------------------------------------------

#include "rpcContactSolver.h"
#include <cmath>
#include "rpcContact.h"
#include "rpcIsland.h"
#include "../common/rpcMemory.h"
#include "rpcBody.h"
#include "../common/rpcGeometry.h"
#include "../common/rpcSettings.h"

//--------------------------------------------------------------------------------------------------
// rpcContactSolver
//--------------------------------------------------------------------------------------------------
void rpcContactSolver::Initialize( rpcIsland *island )
{
	m_island = island;
	m_contactCount = island->m_contactCount;
	m_contacts = island->m_contactStates.data( );
	m_velocities = m_island->m_velocities.data( );
	m_enableFriction = island->m_enableFriction;
}

//--------------------------------------------------------------------------------------------------
void rpcContactSolver::ShutDown( void )
{
	for ( i32 i = 0; i < m_contactCount; ++i )
	{
		rpcContactConstraintState *c = m_contacts + i;
		rpcContactConstraint *cc = m_island->m_contacts[ i ];

		for ( i32 j = 0; j < c->contactCount; ++j )
		{
			// srcIndex, not j: island setup drops points that separated since the
			// last detection pass (TGS), so state order no longer matches the
			// manifold. Writing by j would hand a warm-start impulse to a
			// different contact point.
			rpcContact *oc = cc->manifold.contacts + c->contacts[ j ].srcIndex;
			rpcContactState *cs = c->contacts + j;
			oc->normalImpulse = cs->normalImpulse;
			oc->tangentImpulse[ 0 ] = cs->tangentImpulse[ 0 ];
			oc->tangentImpulse[ 1 ] = cs->tangentImpulse[ 1 ];
		}
	}
}

//--------------------------------------------------------------------------------------------------
void rpcContactSolver::PreSolve( void )
{
	for ( i32 i = 0; i < m_contactCount; ++i )
	{
		rpcContactConstraintState *cs = m_contacts + i;

		rpcVec3 vA = m_velocities[ cs->indexA ].v;
		rpcVec3 wA = m_velocities[ cs->indexA ].w;
		rpcVec3 vB = m_velocities[ cs->indexB ].v;
		rpcVec3 wB = m_velocities[ cs->indexB ].w;

		for ( i32 j = 0; j < cs->contactCount; ++j )
		{
			rpcContactState *c = cs->contacts + j;

			// Precalculate JM^-1JT for contact and friction constraints
			rpcVec3 raCn = rpcCross( c->ra, cs->normal );
			rpcVec3 rbCn = rpcCross( c->rb, cs->normal );
			r32 nm = cs->mA + cs->mB;
			r32 tm[ 2 ];
			tm[ 0 ] = nm;
			tm[ 1 ] = nm;

			nm += rpcDot( raCn, cs->iA * raCn ) + rpcDot( rbCn, cs->iB * rbCn );
			c->normalMass = rpcInvert( nm );

			for ( i32 i = 0; i < 2; ++i )
			{
				rpcVec3 raCt = rpcCross( cs->tangentVectors[ i ], c->ra );
				rpcVec3 rbCt = rpcCross( cs->tangentVectors[ i ], c->rb );
				tm[ i ] += rpcDot( raCt, cs->iA * raCt ) + rpcDot( rbCt, cs->iB * rbCt );
				c->tangentMass[ i ] = rpcInvert( tm[ i ] );
			}

			// Position work does NOT live in the velocity solve: Baumgarte-
			// as-velocity injects real kinetic energy (0.2/dt × depth reached
			// 19 m/s at 480 Hz and launched piles skyward), which would force
			// the gates to hide behind a velocity clip. Penetration is
			// resolved by the energy-neutral projection in SolvePosition();
			// `bias` carries restitution only — a physical bounce term.
			c->bias = r32( 0.0 );

			// Warm start contact
			rpcVec3 P = cs->normal * c->normalImpulse;

			if ( m_enableFriction )
			{
				P += cs->tangentVectors[ 0 ] * c->tangentImpulse[ 0 ];
				P += cs->tangentVectors[ 1 ] * c->tangentImpulse[ 1 ];
			}

			vA -= P * cs->mA;
			wA -= cs->iA * rpcCross( c->ra, P );

			vB += P * cs->mB;
			wB += cs->iB * rpcCross( c->rb, P );

			// Add in restitution bias
			r32 dv = rpcDot( vB + rpcCross( wB, c->rb ) - vA - rpcCross( wA, c->ra ), cs->normal );

			if ( dv < -r32( 1.0 ) )
				c->bias += -(cs->restitution) * dv;
		}

		m_velocities[ cs->indexA ].v = vA;
		m_velocities[ cs->indexA ].w = wA;
		m_velocities[ cs->indexB ].v = vB;
		m_velocities[ cs->indexB ].w = wB;
	}
}

//--------------------------------------------------------------------------------------------------
void rpcContactSolver::Solve( )
{
	for ( i32 i = 0; i < m_contactCount; ++i )
	{
		rpcContactConstraintState *cs = m_contacts + i;

		rpcVec3 vA = m_velocities[ cs->indexA ].v;
		rpcVec3 wA = m_velocities[ cs->indexA ].w;
		rpcVec3 vB = m_velocities[ cs->indexB ].v;
		rpcVec3 wB = m_velocities[ cs->indexB ].w;

		for ( i32 j = 0; j < cs->contactCount; ++j )
		{
			rpcContactState *c = cs->contacts + j;

			// relative velocity at contact
			rpcVec3 dv = vB + rpcCross( wB, c->rb ) - vA - rpcCross( wA, c->ra );

			// Normal
			{
				dv = vB + rpcCross( wB, c->rb ) - vA - rpcCross( wA, c->ra );

				// Normal impulse
				r32 vn = rpcDot( dv, cs->normal );

				// Factor in positional bias to calculate impulse scalar j
				r32 lambda = c->normalMass * (-vn + c->bias);

				// Clamp impulse
				r32 tempPN = c->normalImpulse;
				c->normalImpulse = rpcMax( tempPN + lambda, r32( 0.0 ) );
				lambda = c->normalImpulse - tempPN;

				// Apply impulse
				rpcVec3 impulse = cs->normal * lambda;
				vA -= impulse * cs->mA;
				wA -= cs->iA * rpcCross( c->ra, impulse );

				vB += impulse * cs->mB;
				wB += cs->iB * rpcCross( c->rb, impulse );
			}

			// Project the accumulated impulse onto the Coulomb disk using
			// this iteration's normal impulse, including on contact release.
			if ( m_enableFriction )
			{
				dv = vB + rpcCross( wB, c->rb ) - vA - rpcCross( wA, c->ra );
				r32 pt[2];
				for ( int k = 0; k < 2; ++k )
					pt[k] = c->tangentImpulse[k] - rpcDot( dv, cs->tangentVectors[k] ) * c->tangentMass[k];
				const r32 radius = cs->friction * c->normalImpulse;
				const r32 norm = std::sqrt( pt[0] * pt[0] + pt[1] * pt[1] );
				const r32 scale = norm > radius ? radius / norm : 1.f;
				for ( int k = 0; k < 2; ++k )
				{
					const r32 next = pt[k] * scale;
					const rpcVec3 impulse = cs->tangentVectors[k] * (next - c->tangentImpulse[k]);
					c->tangentImpulse[k] = next;
					vA -= impulse * cs->mA;
					wA -= cs->iA * rpcCross( c->ra, impulse );
					vB += impulse * cs->mB;
					wB += cs->iB * rpcCross( c->rb, impulse );
				}
			}
		}

		m_velocities[ cs->indexA ].v = vA;
		m_velocities[ cs->indexA ].w = wA;
		m_velocities[ cs->indexB ].v = vB;
		m_velocities[ cs->indexB ].w = wB;
	}
}

//--------------------------------------------------------------------------------------------------
// Energy-neutral penetration resolution. Moves world centers apart along the
// contact normal WITHOUT touching linear/angular velocity, so no kinetic
// energy is created at any tick rate — this is what lets the gates run with
// RPC_NO_VELOCITY_CLIP=1. Depth per contact is bounded by
// RPC_MAX_LINEAR_CORRECTION, a POSITION budget in metres (not a velocity
// clip); over-correction separates the pair, which simply stops firing the
// next substep, so the budget cannot accumulate into a launch.
void rpcContactSolver::SolvePosition( void )
{
	for ( i32 i = 0; i < m_contactCount; ++i )
	{
		rpcContactConstraintState *cs = m_contacts + i;

		for ( i32 j = 0; j < cs->contactCount; ++j )
		{
			rpcContactState *c = cs->contacts + j;

			// Narrowphase convention: negative = overlap.
			if ( c->penetration >= -RPC_PENETRATION_SLOP )
				continue;

			r32 depth = -( c->penetration + RPC_PENETRATION_SLOP );
			if ( depth > RPC_MAX_LINEAR_CORRECTION )
				depth = RPC_MAX_LINEAR_CORRECTION;

			const r32 totalInvMass = cs->mA + cs->mB;
			if ( totalInvMass <= r32( 0.0 ) )
				continue;

			rpcBody *bodyA = m_island->m_bodies[ cs->indexA ];
			rpcBody *bodyB = m_island->m_bodies[ cs->indexB ];

			// Normal points A -> B: push each side away, weighted by inverse
			// mass (statics have mA/mB = 0 and never move).
			const rpcVec3 push = cs->normal * ( depth / totalInvMass );
			if ( cs->mA > r32( 0.0 ) )
				bodyA->m_worldCenter -= push * cs->mA;
			if ( cs->mB > r32( 0.0 ) )
				bodyB->m_worldCenter += push * cs->mB;
		}
	}
}
