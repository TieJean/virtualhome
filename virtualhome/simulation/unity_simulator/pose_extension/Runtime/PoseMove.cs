using System.Collections.Generic;
using System.Globalization;
using Newtonsoft.Json;
using StoryGenerator.Communication;
using UnityEngine;
using UnityEngine.AI;

public static class PoseMove
{
    // Warp accepts the requested Y, but on the following Unity tick an
    // enabled agent projects the root back onto the NavMesh. Keep the
    // transform in charge while observing, then return control to Unity
    // before an ordinary scripted action or reset.
    private static readonly HashSet<NavMeshAgent> pinned = new HashSet<NavMeshAgent>();

    public static void BeforeRequest(NetworkRequest request)
    {
        switch (request.action)
        {
            case "render_script":
            case "clear":
            case "environment":
            case "fast_reset":
                foreach (var agent in pinned)
                    if (agent != null)
                        agent.updatePosition = true;
                pinned.Clear();
                break;
        }
    }

    // The stock room boxes omit some traversable doorways. Recorded-pose moves
    // use NavMeshAgent.Warp's outcome there. Position-only calls keep the room gate.
    public static bool IsPoseRequest(NetworkRequest request) => request.stringParams.Count == 2;

    public static void Apply(NavMeshAgent agent, Vector3 position, NetworkRequest request, NetworkResponse response)
    {
        if (request.stringParams.Count == 1)
        {
            if (pinned.Remove(agent))
                agent.updatePosition = true;
            agent.Warp(position);
            return;
        }
        float yaw;
        response.success = false;
        if (!float.TryParse(request.stringParams[1], NumberStyles.Float, CultureInfo.InvariantCulture, out yaw)
            || float.IsInfinity(yaw) || float.IsNaN(yaw) || !agent.Warp(position))
            return;

        if (agent.updatePosition)
        {
            pinned.Add(agent);
            agent.updatePosition = false;
        }
        Transform root = agent.transform;
        root.position = position;
        root.rotation = Quaternion.Euler(0f, yaw, 0f);
        Vector3 actual = root.position;
        Quaternion rotation = root.rotation;
        response.message = JsonConvert.SerializeObject(new {
            root_position = new[] {actual.x, actual.y, actual.z},
            root_rotation = new[] {rotation.x, rotation.y, rotation.z, rotation.w}
        });
        response.success = true;
    }
}
