using System;
using UnityEngine;
using System.Collections;

public class Rigid_Bunny : MonoBehaviour 
{
	bool launched 		= false;
	float dt 			= 0.015f;
	Vector3 v 			= new Vector3(0, 0, 0);	// velocity
	Vector3 w 			= new Vector3(0, 0, 0);	// angular velocity
	
	float mass;									// mass
	Matrix4x4 I_ref;							// reference inertia

	float linear_decay	= 0.999f;				// for velocity decay
	float angular_decay	= 0.98f;				
	float restitution 	= 0.5f;					// for collision


	// Use this for initialization
	void Start () 
	{		
		Mesh mesh = GetComponent<MeshFilter>().mesh;
		Vector3[] vertices = mesh.vertices;

		float m=1;
		mass=0;
		for (int i=0; i<vertices.Length; i++) 
		{
			mass += m;
			float diag=m*vertices[i].sqrMagnitude;
			I_ref[0, 0]+=diag;
			I_ref[1, 1]+=diag;
			I_ref[2, 2]+=diag;
			I_ref[0, 0]-=m*vertices[i][0]*vertices[i][0];
			I_ref[0, 1]-=m*vertices[i][0]*vertices[i][1];
			I_ref[0, 2]-=m*vertices[i][0]*vertices[i][2];
			I_ref[1, 0]-=m*vertices[i][1]*vertices[i][0];
			I_ref[1, 1]-=m*vertices[i][1]*vertices[i][1];
			I_ref[1, 2]-=m*vertices[i][1]*vertices[i][2];
			I_ref[2, 0]-=m*vertices[i][2]*vertices[i][0];
			I_ref[2, 1]-=m*vertices[i][2]*vertices[i][1];
			I_ref[2, 2]-=m*vertices[i][2]*vertices[i][2];
		}
		I_ref [3, 3] = 1;
	}
	
	Matrix4x4 Get_Cross_Matrix(Vector3 a)
	{
		//Get the cross product matrix of vector a
		Matrix4x4 A = Matrix4x4.zero;
		A [0, 0] = 0; 
		A [0, 1] = -a [2]; 
		A [0, 2] = a [1]; 
		A [1, 0] = a [2]; 
		A [1, 1] = 0; 
		A [1, 2] = -a [0]; 
		A [2, 0] = -a [1]; 
		A [2, 1] = a [0]; 
		A [2, 2] = 0; 
		A [3, 3] = 1;
		return A;
	}

	// In this function, update v and w by the impulse due to the collision with
	//a plane <P, N>
	void Collision_Impulse(Vector3 P, Vector3 N)
	{
		Vector3 X = transform.position;
		Quaternion Q = transform.rotation;
		
		int collision_count = 0;
		Vector3 sum_r_world = Vector3.zero;
		Vector3 sum_v_world = Vector3.zero;
		
		Mesh mesh = GetComponent<MeshFilter>().mesh;
		Vector3[] vertices = mesh.vertices;

		for (int i = 0; i < vertices.Length; i++)
		{
			Vector3 r_local = vertices[i];
			Vector3 r_world = Q * r_local;
			Vector3 x_i = X + r_world; // x_i = x + Rr_i
			Vector3 v_i = v + Vector3.Cross(w, r_world); // v_i = v + w x Rr_i

			float distance = Vector3.Dot(x_i - P, N);
			// A simple dot product distance here. We can measure distance w/ buffer tho

			if (distance < 0 && Vector3.Dot(v_i, N) < 0)
			{
				sum_r_world += r_world;
				sum_v_world += v_i;
				collision_count++;
			}
		}

		if (collision_count == 0) return;
		
		// Vector3 v_avg = sum_v_world / collision_count;
		// Should use the original velocity instead
		Vector3 v_avg = v;
		Vector3 r_avg = sum_r_world / collision_count;
		Vector3 x_avg = X + r_avg;

		Vector3 v_avg_n = Vector3.Dot(v_avg, N) * N;
		Vector3 v_avg_t = v_avg - v_avg_n;
		// For calculating v_N and v_T assume mu_N = mu_T = restitution
		float a = Mathf.Max(0, 1 - restitution * (1 + restitution) * v_avg_n.magnitude / v_avg_t.magnitude);
		Vector3 v_avg_new_n = -v_avg_n * restitution;
		Vector3 v_avg_new_t = v_avg_t * a;
		Vector3 v_avg_new = v_avg_new_n + v_avg_new_t;
		
		// impulse j
		Matrix4x4 R = Matrix4x4.TRS(Vector3.zero, Q, Vector3.one); // Rotation Matrix
		Matrix4x4 I = R * I_ref * Matrix4x4.Transpose(R);
		Matrix4x4 Rr_star = Get_Cross_Matrix(r_avg);
		Matrix4x4 M_inverse = Matrix4x4.Scale(Vector3.one / mass);
		Matrix4x4 I_inverse = Matrix4x4.Inverse(I);
		// TODO
		Matrix4x4 tmp = Rr_star * (I_inverse * Rr_star);
		Matrix4x4 K = Matrix4x4.identity;
		K[0, 0] /= mass;
		K[1, 1] /= mass;
		K[2, 2] /= mass;
		K[3, 3] /= mass;
		
		K[0, 0] -= tmp[0, 0];
		K[0, 1] -= tmp[0, 1];
		K[0, 2] -= tmp[0, 2];
		K[1, 0] -= tmp[1, 0];
		K[1, 1] -= tmp[1, 1];
		K[1, 2] -= tmp[1, 2];
		K[2, 0] -= tmp[2, 0];
		K[2, 1] -= tmp[2, 1];
		K[2, 2] -= tmp[2, 2];

		Vector3 j = Matrix4x4.Inverse(K).MultiplyPoint3x4(v_avg_new - v_avg);
		v += j / mass;
		w += I_inverse.MultiplyPoint3x4(Rr_star.MultiplyPoint3x4(j));
	}


	// Update is called once per frame
	void Update () 
	{
		//Game Control
		if(Input.GetKey("r"))
		{
			transform.position = new Vector3 (0, 0.6f, 0);
			transform.rotation = Quaternion.identity;
			restitution = 0.3f;
			launched=false;
		}
		if(Input.GetKey("l"))
		{
			v = new Vector3 (5, 2, 0);
			launched=true;
		}

		// Part I: Update velocities
		Vector3 gravity = new Vector3(0, -9.8f, 0);
		if (launched)
		{
			v += gravity * dt;
		}
		v *= linear_decay;
		w *= angular_decay;
		
		// Part II: Collision Impulse
		Collision_Impulse(new Vector3(0, 0.01f, 0), new Vector3(0, 1, 0));
		Collision_Impulse(new Vector3(2, 0, 0), new Vector3(-1, 0, 0));

		// Part III: Update position & orientation
		//Update linear status
		Vector3 x    = transform.position;
		if (launched) {x += v * dt;}
		//Update angular status
		Quaternion q = transform.rotation;
		if (launched)
		{
			Quaternion quat_w = new Quaternion(w.x, w.y, w.z, 0);
			Quaternion dq_dt = quat_w * q; 
			float factor = 0.5f * dt;
			
			q.x += dq_dt.x * factor;
			q.y += dq_dt.y * factor;
			q.z += dq_dt.z * factor;
			q.w += dq_dt.w * factor;
			
			q = q.normalized; 
		}

		// Part IV: Assign to the object
		transform.position = x;
		transform.rotation = q;
	}
}
