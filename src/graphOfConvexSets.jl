"""
    GraphModel{T, G <: Graphs.AbstractGraph{T}, M <: JuMP.AbstractModel} <: Graphs.AbstractGraph{T}

An [`Graphs.AbstractGraph`](@ref) that represents a Graph of Convex Sets.

A GCS is represented by a graph and a JuMP model.
"""
struct GraphModel{T, G <: Graphs.AbstractGraph{T}, M <: JuMP.AbstractModel} <: Graphs.AbstractGraph{T}
    graph::G
    model::M

    """
        GraphModel(g::G[, @nospecialize(optimizer_factory = none); kwargs...]) where {T, G <: Graphs.AbstractGraph{T}}

    Return a GraphModel with G as graphstructure and initializing the JuMP model with the optional optimizer_factory.

    # Examples
    ```jldoctest
    julia> g = GCS.GraphModel(Graphs.SimpleDiGraph(),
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
    GraphsOfConvexSets.GraphModel{Int64, Graphs.SimpleGraphs.SimpleDiGraph{Int64}, Model}(Graphs.SimpleGraphs.SimpleDiGraph{Int64}(0, Vector{Int64}[], Vector{Int64}[]), A JuMP Model
    ├ solver: Pajarito
    ├ objective_sense: FEASIBILITY_SENSE
    ├ num_variables: 0
    ├ num_constraints: 0
    └ Names registered in the model: none)
    ```
    """
    function GraphModel(
        g::G,
        @nospecialize(optimizer_factory = nothing);
        kwargs...
    ) where {T, G <: Graphs.AbstractGraph{T}}
        if optimizer_factory !== nothing
            return new{T, G, JuMP.Model}(g, JuMP.Model(() -> Optimizer(optimizer_factory); kwargs...))
        else
            return new{T, G, JuMP.Model}(g, JuMP.Model(; kwargs...))
        end
    end
end

Graphs.nv(g::GraphModel) = Graphs.nv(g.graph)
Graphs.vertices(g::GraphModel) = Graphs.vertices(g.graph)
Graphs.has_vertex(g::GraphModel, v::Integer) = Graphs.has_vertex(g.graph, v)
Graphs.add_vertex!(g::GraphModel) = Graphs.add_vertex!(g.graph)
Graphs.add_vertices!(g::GraphModel, n::Integer) = Graphs.add_vertices!(g.graph, n)
Graphs.rem_vertex!(g::GraphModel, v::Integer) = Graphs.rem_vertex!(g.graph, v)
# TODO : Remove variables, constraints and cost associated to v when removing v

Graphs.ne(g::GraphModel) = Graphs.ne(g.graph)
Graphs.edgetype(g::GraphModel) = Graphs.edgetype(g.graph)
Graphs.edges(g::GraphModel) = Graphs.edges(g.graph)
Graphs.has_edge(g::GraphModel, s::I, d::I) where {I <: Integer} = Graphs.has_edge(g.graph, s, d)
Graphs.add_edge!(g::GraphModel, s::I, d::I) where {I <: Integer} = Graphs.add_edge!(g.graph, s, d)
Graphs.rem_edge!(g::GraphModel, s::I, d::I) where {I <: Integer} = Graphs.rem_edge!(g.graph, s, d)
# TODO : Remove variables, constraints and cost associated to (s,d) when removing (s,d)

Graphs.is_directed(g::GraphModel) = Graphs.is_directed(g.graph)
Graphs.inneighbors(g::GraphModel, v::I) where {I <: Integer} = Graphs.inneighbors(g.graph, v)
Graphs.outneighbors(g::GraphModel, v::I) where {I <: Integer} = Graphs.outneighbors(g.graph, v)


####################################################################################


struct Vertex{M <: JuMP.AbstractModel, T<:Integer} <: JuMP.AbstractModel
    g::GraphModel
    model::M
    vertex::T

    function Vertex(g::GraphModel{T,G,M}, v::T) where {M <: JuMP.AbstractModel, T<:Integer, G<:Graphs.AbstractGraph{T}}
        Graphs.has_vertex(g,v) || throw(BoundsError("The graph g does not have a vertex $(v). You can add it through the add_vertex! method."))
        return new{M,T}(g, g.model, v)
    end
end
Base.broadcastable(v::Vertex) = Ref(v)
JuMP.object_dictionary(v::Vertex) = JuMP.object_dictionary(v.model)

function JuMP.add_variable(v::Vertex, var...)
    var_ref = JuMP.add_variable(v.model, var...)
    MOI.set(v.model, VariableVertexOrEdge(), var_ref, v.vertex)
    return var_ref
end
function JuMP.add_constraint(v::Vertex, con, var...)
    _check(JuMP.backend(v.model), con, JuMP.moi_function(con), v.vertex)
    con_ref = JuMP.add_constraint(v.model, con, var...)
    MOI.set(v.model, ConstraintVertexOrEdge(), con_ref, v.vertex)
    return con_ref
end
function JuMP.set_objective_function(v::Vertex, func)
    _check(JuMP.backend(v.model), func, JuMP.moi_function(func), v.vertex)
    MOI.set(v.model, VertexOrEdgeObjective(v.vertex), JuMP.moi_function(func))
end

####################################################################################

struct Vertices{M <: JuMP.AbstractModel, T<:Integer} <: JuMP.AbstractModel
    g::GraphModel
    model::M
    vertices::Vector{T}

    function Vertices(g::GraphModel{T,G,M}, vs) where {M <: JuMP.AbstractModel, T<:Integer, G<:Graphs.AbstractGraph{T}}
        all(Graphs.has_vertex.(g,vs)) || throw(BoundsError("The graph g does not have all vertices in $(vs). You can add it through the add_vertex! method."))
        return new{M,T}(g, g.model, vs)
    end
    Vertices(g::GraphModel{T,G,M}) where {M <: JuMP.AbstractModel, T<:Integer, G<:Graphs.AbstractGraph{T}} = Vertices(g, Graphs.vertices(g))
end
Base.size(v::Vertices) = Base.size(v.vertices)
Base.length(v::Vertices) = Base.length(v.vertices)
function Base.iterate(v::Vertices, args...)
    item_state = Base.iterate(v.vertices, args...)
    if isnothing(item_state)
        return nothing
    end
    item, state = item_state
    return Vertex(v.g, item), state
end
JuMP.object_dictionary(vs::Vertices) = JuMP.object_dictionary(vs.model)

function JuMP.add_variable(vs::Vertices, var...)
    var_ref = [JuMP.add_variable(vs.model, var...) for _ in eachindex(vs.vertices)]
    MOI.set.(vs.model, VariableVertexOrEdge(), var_ref, vs.vertices)
    return var_ref
end

# Base.broadcastable(vs::Vertices) = Ref(vs)
# function JuMP.add_constraint(vs::Vertices, con, var...)
#     # _check(JuMP.backend(v.model), con, JuMP.moi_function(con), vs.vertices)
#     println("Hello")
#     println(con)
#     con_ref = JuMP.add_constraint(vs.model, con, var...)
#     MOI.set(vs.model, ConstraintVertexOrEdge(), con_ref, vs.vertices)
#     return con_ref
# end
# function JuMP.set_objective_function(v::Vertices, func)
#     _check(JuMP.backend(v.model), func, JuMP.moi_function(func), v.vertex)
#     MOI.set(v.model, VertexOrEdgeObjective(v.vertex), JuMP.moi_function(func))
# end

####################################################################################

struct Edge{M <: JuMP.AbstractModel, T<:Integer} <: JuMP.AbstractModel
    g::GraphModel
    model::M
    edge::Tuple{T, T}

    function Edge(g::GraphModel{T,G,M}, s::T, d::T) where {M <: JuMP.AbstractModel, T <: Integer, G<: Graphs.AbstractGraph{T}}
        Graphs.has_edge(g,s,d) || throw(BoundsError("The graph g does not have an edge from $(s) to $(d). You can add it through the add_edge! method."))
        return new{M,T}(g, g.model, (s,d))
    end
end
Base.broadcastable(e::Edge) = Ref(e)
JuMP.object_dictionary(e::Edge) = JuMP.object_dictionary(e.model)

function JuMP.add_variable(e::Edge, var...)
    var_ref = JuMP.add_variable(e.model, var...)
    MOI.set(e.model, VariableVertexOrEdge(), var_ref, e.edge)
    return var_ref
end
function JuMP.add_constraint(e::Edge, con, var...)
    _check(JuMP.backend(e.model), con, JuMP.moi_function(con), e.edge)
    con_ref = JuMP.add_constraint(e.model, con, var...)
    MOI.set(e.model, ConstraintVertexOrEdge(), con_ref, e.edge)
    return con_ref
end
function JuMP.set_objective_function(e::Edge, func)
    _check(JuMP.backend(e.model), func, JuMP.moi_function(func), e.edge)
    MOI.set(e.model, VertexOrEdgeObjective(e.edge), JuMP.moi_function(func))
end

####################################################################################

# TODO : extract model associated to a given vertex/edge (see what has been done for the serializer)

function shortest_path(g::GraphModel{T,G,M}, s::T, t::T) where {M,T,G}
    Graphs.has_vertex(g, s) || Graphs.has_vertex(g, t) || throw(ArgumentError("The graph g does not have either vertex $(s), either vertex $(t)."))

    JuMP.set_objective_sense(g.model, MOI.MIN_SENSE)
    MOI.set(g.model, Problem(), ShortestPathProblem(s,t))
    JuMP.optimize!(g.model)
end