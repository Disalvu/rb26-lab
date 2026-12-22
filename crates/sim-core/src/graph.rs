//! Grafo de componentes da E2.
//!
//! Componentes, portas e arestas vivem em arenas (`Vec`) com IDs inteiros
//! estáveis. O estado físico é um vetor plano `f64`; cada componente guarda
//! apenas o deslocamento e o tamanho da sua fatia. Nada de referências
//! cíclicas, `HashMap` no loop físico ou soma paralela não determinística.

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ComponentId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PortId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortKind {
    Mechanical,
    Fluid,
    Thermal,
    Signal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComponentKind {
    Crankshaft,
    Cylinder,
    ThrottleBody,
    Plenum,
    ExhaustBank,
    Turbocharger,
    Clutch,
    Gearbox,
    Dynamometer,
    Sensor,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Component {
    pub id: ComponentId,
    pub name: String,
    pub kind: ComponentKind,
    pub state_offset: usize,
    pub state_len: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Port {
    pub id: PortId,
    pub component: ComponentId,
    pub name: String,
    pub kind: PortKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Edge {
    pub from: PortId,
    pub to: PortId,
    pub kind: PortKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GraphError {
    UnknownComponent,
    UnknownPort,
    PortKindMismatch,
    StateIndexOutOfRange,
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Graph {
    components: Vec<Component>,
    ports: Vec<Port>,
    edges: Vec<Edge>,
    state: Vec<f64>,
    derivatives: Vec<f64>,
}

impl Graph {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_component(
        &mut self,
        name: impl Into<String>,
        kind: ComponentKind,
        initial_state: &[f64],
    ) -> ComponentId {
        let id = ComponentId(self.components.len() as u32);
        let state_offset = self.state.len();
        self.state.extend_from_slice(initial_state);
        self.derivatives.resize(self.state.len(), 0.0);
        self.components.push(Component {
            id,
            name: name.into(),
            kind,
            state_offset,
            state_len: initial_state.len(),
        });
        id
    }

    pub fn add_port(
        &mut self,
        component: ComponentId,
        name: impl Into<String>,
        kind: PortKind,
    ) -> Result<PortId, GraphError> {
        if self.component(component).is_none() {
            return Err(GraphError::UnknownComponent);
        }
        let id = PortId(self.ports.len() as u32);
        self.ports.push(Port {
            id,
            component,
            name: name.into(),
            kind,
        });
        Ok(id)
    }

    pub fn connect(&mut self, from: PortId, to: PortId) -> Result<(), GraphError> {
        let from_port = self.port(from).ok_or(GraphError::UnknownPort)?;
        let to_port = self.port(to).ok_or(GraphError::UnknownPort)?;
        if from_port.kind != to_port.kind {
            return Err(GraphError::PortKindMismatch);
        }
        self.edges.push(Edge {
            from,
            to,
            kind: from_port.kind,
        });
        Ok(())
    }

    pub fn component(&self, id: ComponentId) -> Option<&Component> {
        self.components.get(id.0 as usize)
    }

    pub fn port(&self, id: PortId) -> Option<&Port> {
        self.ports.get(id.0 as usize)
    }

    pub fn components(&self) -> &[Component] {
        &self.components
    }

    pub fn ports(&self) -> &[Port] {
        &self.ports
    }

    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }

    pub fn state(&self) -> &[f64] {
        &self.state
    }

    pub fn state_mut(&mut self) -> &mut [f64] {
        &mut self.state
    }

    pub fn component_state(&self, id: ComponentId) -> Option<&[f64]> {
        let component = self.component(id)?;
        Some(&self.state[component.state_offset..component.state_offset + component.state_len])
    }

    pub fn clear_derivatives(&mut self) {
        self.derivatives.fill(0.0);
    }

    pub fn add_derivative(&mut self, state_index: usize, value: f64) -> Result<(), GraphError> {
        let slot = self
            .derivatives
            .get_mut(state_index)
            .ok_or(GraphError::StateIndexOutOfRange)?;
        *slot += value;
        Ok(())
    }

    /// Fluxo conservativo entre dois slots de estado: o que sai de um entra
    /// no outro. É a primitiva que massa/energia vão usar nas próximas etapas.
    pub fn add_conservative_flux(
        &mut self,
        from_state_index: usize,
        to_state_index: usize,
        rate: f64,
    ) -> Result<(), GraphError> {
        if from_state_index >= self.derivatives.len()
            || to_state_index >= self.derivatives.len()
        {
            return Err(GraphError::StateIndexOutOfRange);
        }
        self.derivatives[from_state_index] -= rate;
        self.derivatives[to_state_index] += rate;
        Ok(())
    }

    pub fn integrate_euler(&mut self, dt_seconds: f64) {
        for (state, derivative) in self.state.iter_mut().zip(&self.derivatives) {
            *state += *derivative * dt_seconds;
        }
        self.clear_derivatives();
    }

    pub fn state_sum(&self) -> f64 {
        self.state.iter().sum()
    }
}

/// Esqueleto topológico do RB26DETT para a E2.
///
/// Ainda não há dinâmica nos componentes: o objetivo é provar arena, portas,
/// arestas e estado plano com a topologia real — seis cilindros, seis
/// borboletas, bancos de escape 1-2-3/4-5-6 e dois turbos em paralelo.
pub fn build_rb26_skeleton() -> Graph {
    let mut graph = Graph::new();

    let crank = graph.add_component(
        "Virabrequim",
        ComponentKind::Crankshaft,
        &[0.0, 0.0], // ângulo, velocidade angular
    );
    let crank_out = graph
        .add_port(crank, "saída mecânica", PortKind::Mechanical)
        .expect("componente recém-criado");

    let plenum = graph.add_component(
        "Plenum / caixa do coletor",
        ComponentKind::Plenum,
        &[0.0, 0.0], // massa, energia interna
    );
    let plenum_out = graph
        .add_port(plenum, "saída para borboletas", PortKind::Fluid)
        .expect("componente recém-criado");

    let exhaust_a = graph.add_component(
        "Coletor de escape 1-2-3",
        ComponentKind::ExhaustBank,
        &[0.0, 0.0],
    );
    let exhaust_b = graph.add_component(
        "Coletor de escape 4-5-6",
        ComponentKind::ExhaustBank,
        &[0.0, 0.0],
    );
    let exhaust_a_out = graph
        .add_port(exhaust_a, "para turbina A", PortKind::Fluid)
        .expect("componente recém-criado");
    let exhaust_b_out = graph
        .add_port(exhaust_b, "para turbina B", PortKind::Fluid)
        .expect("componente recém-criado");

    let turbo_a = graph.add_component(
        "Turbo A (cilindros 1-2-3)",
        ComponentKind::Turbocharger,
        &[0.0], // velocidade angular do eixo
    );
    let turbo_b = graph.add_component(
        "Turbo B (cilindros 4-5-6)",
        ComponentKind::Turbocharger,
        &[0.0],
    );
    let turbo_a_in = graph
        .add_port(turbo_a, "entrada da turbina", PortKind::Fluid)
        .expect("componente recém-criado");
    let turbo_b_in = graph
        .add_port(turbo_b, "entrada da turbina", PortKind::Fluid)
        .expect("componente recém-criado");
    graph
        .connect(exhaust_a_out, turbo_a_in)
        .expect("portas de fluido");
    graph
        .connect(exhaust_b_out, turbo_b_in)
        .expect("portas de fluido");

    for cylinder_number in 1..=6 {
        let throttle = graph.add_component(
            format!("Borboleta {cylinder_number}"),
            ComponentKind::ThrottleBody,
            &[0.0], // abertura
        );
        let throttle_in = graph
            .add_port(throttle, "entrada", PortKind::Fluid)
            .expect("componente recém-criado");
        let throttle_out = graph
            .add_port(throttle, "corredor pós-borboleta", PortKind::Fluid)
            .expect("componente recém-criado");
        graph
            .connect(plenum_out, throttle_in)
            .expect("portas de fluido");

        let cylinder = graph.add_component(
            format!("Cilindro {cylinder_number}"),
            ComponentKind::Cylinder,
            &[0.0, 0.0, 0.0], // massa, energia, fração queimada
        );
        let intake = graph
            .add_port(cylinder, "admissão", PortKind::Fluid)
            .expect("componente recém-criado");
        let exhaust = graph
            .add_port(cylinder, "escape", PortKind::Fluid)
            .expect("componente recém-criado");
        let mechanical = graph
            .add_port(cylinder, "biela-manivela", PortKind::Mechanical)
            .expect("componente recém-criado");
        graph
            .connect(throttle_out, intake)
            .expect("portas de fluido");
        graph
            .connect(mechanical, crank_out)
            .expect("portas mecânicas");

        let bank = if cylinder_number <= 3 {
            exhaust_a
        } else {
            exhaust_b
        };
        let bank_in = graph
            .add_port(
                bank,
                format!("entrada do cilindro {cylinder_number}"),
                PortKind::Fluid,
            )
            .expect("componente recém-criado");
        graph.connect(exhaust, bank_in).expect("portas de fluido");
    }

    let clutch = graph.add_component("Embreagem", ComponentKind::Clutch, &[1.0]);
    let clutch_in = graph
        .add_port(clutch, "entrada", PortKind::Mechanical)
        .expect("componente recém-criado");
    let clutch_out = graph
        .add_port(clutch, "saída", PortKind::Mechanical)
        .expect("componente recém-criado");
    graph
        .connect(crank_out, clutch_in)
        .expect("portas mecânicas");

    let gearbox = graph.add_component("Caixa Getrag 6 marchas", ComponentKind::Gearbox, &[0.0]);
    let gearbox_in = graph
        .add_port(gearbox, "entrada", PortKind::Mechanical)
        .expect("componente recém-criado");
    let gearbox_out = graph
        .add_port(gearbox, "saída / relação final", PortKind::Mechanical)
        .expect("componente recém-criado");
    graph
        .connect(clutch_out, gearbox_in)
        .expect("portas mecânicas");

    let dyno = graph.add_component(
        "Dinamômetro / rolo",
        ComponentKind::Dynamometer,
        &[0.0], // velocidade angular da carga
    );
    let dyno_in = graph
        .add_port(dyno, "entrada", PortKind::Mechanical)
        .expect("componente recém-criado");
    graph
        .connect(gearbox_out, dyno_in)
        .expect("portas mecânicas");

    graph
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_are_stable_and_state_is_flat() {
        let mut graph = Graph::new();
        let a = graph.add_component("A", ComponentKind::Plenum, &[1.0, 2.0]);
        let b = graph.add_component("B", ComponentKind::Cylinder, &[3.0]);
        assert_eq!(a, ComponentId(0));
        assert_eq!(b, ComponentId(1));
        assert_eq!(graph.state(), &[1.0, 2.0, 3.0]);
        assert_eq!(graph.component_state(b), Some(&[3.0][..]));
    }

    #[test]
    fn connect_rejects_mismatched_port_kinds() {
        let mut graph = Graph::new();
        let a = graph.add_component("A", ComponentKind::Crankshaft, &[0.0]);
        let b = graph.add_component("B", ComponentKind::Plenum, &[0.0]);
        let mechanical = graph.add_port(a, "eixo", PortKind::Mechanical).unwrap();
        let fluid = graph.add_port(b, "ar", PortKind::Fluid).unwrap();
        assert_eq!(
            graph.connect(mechanical, fluid),
            Err(GraphError::PortKindMismatch)
        );
    }

    #[test]
    fn conservative_flux_preserves_total() {
        let mut graph = Graph::new();
        graph.add_component("Origem", ComponentKind::Plenum, &[10.0]);
        graph.add_component("Destino", ComponentKind::Cylinder, &[0.0]);
        let before = graph.state_sum();
        graph.add_conservative_flux(0, 1, 4.0).unwrap();
        graph.integrate_euler(0.25);
        assert_eq!(graph.state(), &[9.0, 1.0]);
        assert!((graph.state_sum() - before).abs() < 1e-12);
    }

    #[test]
    fn rb26_skeleton_has_expected_topology() {
        let graph = build_rb26_skeleton();
        // virabrequim + plenum + 2 coletores + 2 turbos + 6 borboletas +
        // 6 cilindros + embreagem + caixa + dinamômetro
        assert_eq!(graph.components().len(), 21);
        assert!(!graph.ports().is_empty());
        assert!(!graph.edges().is_empty());
        assert_eq!(graph.state().len(), 37);
    }
}
