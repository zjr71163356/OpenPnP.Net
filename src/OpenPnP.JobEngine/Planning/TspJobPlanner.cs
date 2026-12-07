using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.JobEngine.Feeders;

namespace OpenPnP.JobEngine.Planning;

public sealed record PlannedPlacement(Placement Placement, IManagedFeeder Feeder);

public sealed record JobPlanResult(
    IReadOnlyList<PlannedPlacement> Sequence,
    double OriginalTravelMm,
    double OptimizedTravelMm);

/// <summary>
/// 贴片路径排程器：采用最近邻构造 + 2-opt 局部搜索（TSP）优化取放总行程。
/// </summary>
public sealed class TspJobPlanner
{
    public JobPlanResult Plan(Board board, FeederRegistry feeders, Location startLocation)
    {
        var items = new List<PlannedPlacement>();
        foreach (var placement in board.Placements)
        {
            if (!placement.Enabled || placement.Type != PlacementType.Placement)
            {
                continue;
            }

            var feeder = feeders.FindFeederForPart(placement.PartId, includeEmpty: true);
            if (feeder is null)
            {
                continue;
            }

            items.Add(new PlannedPlacement(placement, feeder));
        }

        if (items.Count <= 1)
        {
            double dist = ComputeTotalTravel(items, startLocation);
            return new JobPlanResult(items, dist, dist);
        }

        double originalTravel = ComputeTotalTravel(items, startLocation);

        // 1. 最近邻贪心构造初始路径
        var remaining = new List<PlannedPlacement>(items);
        var route = new List<PlannedPlacement>(items.Count);
        var cursor = startLocation;

        while (remaining.Count > 0)
        {
            int bestIdx = 0;
            double bestCost = double.MaxValue;
            for (int i = 0; i < remaining.Count; i++)
            {
                double cost = cursor.Distance2D(remaining[i].Feeder.PickLocation)
                            + remaining[i].Feeder.PickLocation.Distance2D(remaining[i].Placement.Location);
                if (cost < bestCost)
                {
                    bestCost = cost;
                    bestIdx = i;
                }
            }

            var chosen = remaining[bestIdx];
            route.Add(chosen);
            remaining.RemoveAt(bestIdx);
            cursor = chosen.Placement.Location;
        }

        // 2. 2-opt 迭代优化消除交叉路径
        bool improved = true;
        int guard = 0;
        while (improved && guard++ < 50)
        {
            improved = false;
            double bestDist = ComputeTotalTravel(route, startLocation);

            for (int i = 0; i < route.Count - 1; i++)
            {
                for (int k = i + 1; k < route.Count; k++)
                {
                    ReverseSegment(route, i, k);
                    double candidateDist = ComputeTotalTravel(route, startLocation);
                    if (candidateDist + 1e-4 < bestDist)
                    {
                        bestDist = candidateDist;
                        improved = true;
                    }
                    else
                    {
                        ReverseSegment(route, i, k);
                    }
                }
            }
        }

        double optimizedTravel = ComputeTotalTravel(route, startLocation);
        return new JobPlanResult(route, originalTravel, optimizedTravel);
    }

    public static double ComputeTotalTravel(IReadOnlyList<PlannedPlacement> sequence, Location start)
    {
        double total = 0;
        var current = start;
        foreach (var step in sequence)
        {
            total += current.Distance2D(step.Feeder.PickLocation);
            total += step.Feeder.PickLocation.Distance2D(step.Placement.Location);
            current = step.Placement.Location;
        }
        return total;
    }

    private static void ReverseSegment(List<PlannedPlacement> list, int i, int k)
    {
        while (i < k)
        {
            (list[i], list[k]) = (list[k], list[i]);
            i++;
            k--;
        }
    }
}
