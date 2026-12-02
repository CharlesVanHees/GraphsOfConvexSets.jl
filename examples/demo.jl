# Inspired from https://github.com/TobiaMarcucci/gcsopt/blob/main/examples/demo.py

using JuMP
import Pajarito, HiGHS, Hypatia
import GraphsOfConvexSets as GCS
import Graphs

# Data
side = 3
radius = .3

function create_vertices(graph)
    Graphs.add_vertices!(graph, side*side)
    x = @variable(GCS.Vertices(graph), [1:2])
    for v in 1:side*side
        center = [(v-1) ÷ 3 + 1, (v-1)%3 + 1]
        @constraint(GCS.Vertex(graph, v), [radius; x[1][v] - center[1]; x[2][v] - center[2]] ∈ SecondOrderCone())
    end
    return x
end

function create_edges(graph, x)
    for i in 1:side, j in 1:side
        tail = (i-1) * side + j
        heads = []
        if i < side append!(heads, i * side + j) end
        if j < side append!(heads, (i-1) * side + j + 1) end
        for head in heads
            Graphs.add_edge!(graph, tail, head)
            edge = GCS.Edge(graph, tail, head)
            # Cost of the edge
            edge_cost = @variable(edge)
            # push!(cost, edge_cost)
            JuMP.set_objective_function(edge, edge_cost)
            @constraint(edge, [edge_cost; x[1][head] - x[1][tail]; x[2][head] - x[2][tail]] in SecondOrderCone())
        end
    end
end

g = GCS.GraphModel(Graphs.SimpleDiGraph(),
    optimizer_with_attributes(
        Pajarito.Optimizer,
        "oa_solver" => optimizer_with_attributes(
            HiGHS.Optimizer,
            MOI.Silent() => false,
            "mip_feasibility_tolerance" => 1e-8,
            "mip_rel_gap" => 1e-6,
        ),
        "conic_solver" =>
            optimizer_with_attributes(Hypatia.Optimizer, MOI.Silent() => false),
    )
)

x = create_vertices(g)
create_edges(g, x)

GCS.shortest_path(g, 1, side*side)
sol = MOI.get(g.model, GCS.SubGraph())

using GraphPlot
gplot(sol, nodelabel = 1:9, layout = shell_layout)

xv = value.(x)

using Plots
p = plot()

for edge in Graphs.edges(g)
    if Graphs.has_edge(sol, edge)
        v = [Graphs.src(edge), Graphs.dst(edge)]
        plot!(p, getindex.(xv[v], 1), getindex.(xv[v], 2), arrow = true, label = "", color = :grey, linewidth=2)
    end
end

scatter!(p, [1,1,1,2,2,2,3,3,3], [1,2,3,1,2,3,1,2,3], label = "", markerstrokewidth = 0, markersize = 3)

for v in filter(x -> Graphs.degree(sol,x) > 0, Graphs.vertices(sol))
    plot!(p, [(v-1) ÷ 3 + 1, getindex(xv[v], 1)], [(v-1)%3 + 1, getindex(xv[v], 2)], label = "", linestyle = :dash, color = :lightgrey)
    scatter!(p, [getindex(xv[v], 1)], [getindex(xv[v], 2)], label = "$v", markerstrokewidth=0)
end

display(p);