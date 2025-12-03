class EnhancedANFIS(nn.Module):
    def __init__(self, n_inputs=3, n_mfs=3, n_rules=27):
        super().__init__()
        self.n_inputs = n_inputs
        self.n_mfs = n_mfs
        
        # Initialize Gaussian MF parameters (mean, sigma)
        self.mf_centers = nn.Parameter(torch.tensor([
            [20.0, 60.0, 100.0],  # Near, Medium, Far for left
            [20.0, 60.0, 100.0],  # Near, Medium, Far for front
            [20.0, 60.0, 100.0]   # Near, Medium, Far for right
        ]))
        self.mf_sigmas = nn.Parameter(torch.tensor([
            [10.0, 20.0, 30.0],
            [10.0, 20.0, 30.0],
            [10.0, 20.0, 30.0]
        ]))
        
        # Rule consequent parameters (linear functions)
        self.consequent_params = nn.Parameter(
            torch.randn(n_rules, n_inputs + 1)  # +1 for bias
        )
        
        # Rule weights (importance of each rule)
        self.rule_weights = nn.Parameter(torch.ones(n_rules))
    
    def gaussian_mf(self, x, center, sigma):
        return torch.exp(-0.5 * ((x - center) / sigma) ** 2)
    
    def forward(self, x):
        # x shape: [batch, 3]
        batch_size = x.shape[0]
        
        # Calculate membership degrees
        mu = torch.zeros(batch_size, self.n_inputs, self.n_mfs)
        for i in range(self.n_inputs):
            for j in range(self.n_mfs):
                mu[:, i, j] = self.gaussian_mf(
                    x[:, i], 
                    self.mf_centers[i, j], 
                    self.mf_sigmas[i, j]
                )
        
        # Generate all rule combinations (3x3x3 = 27 rules)
        rule_firing = torch.ones(batch_size, 27)
        idx = 0
        for l in range(3):  # Left: 0=near, 1=medium, 2=far
            for f in range(3):  # Front
                for r in range(3):  # Right
                    rule_firing[:, idx] = (
                        mu[:, 0, l] * mu[:, 1, f] * mu[:, 2, r] * 
                        self.rule_weights[idx]
                    )
                    idx += 1
        
        # Normalize firing strengths
        rule_firing_norm = rule_firing / (rule_firing.sum(dim=1, keepdim=True) + 1e-6)
        
        # Calculate rule outputs (linear functions)
        rule_outputs = []
        for i in range(27):
            # Linear function: w0 + w1*x1 + w2*x2 + w3*x3
            output = (
                self.consequent_params[i, 0] + 
                self.consequent_params[i, 1] * x[:, 0] +
                self.consequent_params[i, 2] * x[:, 1] +
                self.consequent_params[i, 3] * x[:, 2]
            )
            rule_outputs.append(output.unsqueeze(1))
        
        rule_outputs = torch.cat(rule_outputs, dim=1)
        
        # Weighted average
        final_output = (rule_firing_norm * rule_outputs).sum(dim=1)
        
        return final_output